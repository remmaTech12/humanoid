"""PPO on the CPU with a left-right symmetric actor and a critic that sees the true state."""

import argparse
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from robot import MIRROR, OBS, OBS_MIRROR, OBS_SIGN, SIGN
from tasks import Batch


def mlp(n, out):
    return nn.Sequential(nn.Linear(n, 256), nn.ELU(), nn.Linear(256, 128), nn.ELU(),
                         nn.Linear(128, 128), nn.ELU(), nn.Linear(128, out))


class Norm(nn.Module):
    def __init__(self, n):
        super().__init__()
        self.register_buffer("mean", torch.zeros(n))
        self.register_buffer("var", torch.ones(n))
        self.register_buffer("count", torch.tensor(1.0))

    def update(self, x):
        k, total = len(x), self.count + len(x)
        d = x.mean(0) - self.mean
        self.var = (self.var * self.count + x.var(0) * k + d**2 * self.count * k / total) / total
        self.mean = self.mean + d * k / total
        self.count = total.clamp(max=2e7)

    def forward(self, x):
        return ((x - self.mean) / (self.var.sqrt() + 1e-2)).clamp(-10, 10)


class Agent(nn.Module):
    def __init__(self, critic):
        super().__init__()
        self.an, self.cn = Norm(OBS), Norm(critic)
        self.actor, self.critic = mlp(OBS, 18), mlp(critic, 1)
        self.logstd = nn.Parameter(torch.full((18,), -0.7))
        with torch.no_grad():
            self.actor[-1].weight *= 0.01
            self.actor[-1].bias.zero_()
        self.oi, self.os = torch.tensor(OBS_MIRROR), torch.tensor(OBS_SIGN, dtype=torch.float32)
        self.ai, self.as_ = torch.tensor(MIRROR), torch.tensor(SIGN, dtype=torch.float32)

    def mean(self, o):
        """Reflecting the robot exactly reflects its actions."""
        a, b = self.actor(self.an(torch.cat([o, o[:, self.oi] * self.os]))).chunk(2)
        return 0.5 * (a + b[:, self.ai] * self.as_)

    def dist(self, o):
        s = self.logstd.clamp(-3.0, 0)
        return torch.distributions.Normal(self.mean(o), (0.5 * (s + s[self.ai])).exp())

    def value(self, c):
        return self.critic(self.cn(c)).squeeze(-1)


def export(agent, task, path, script=None):
    data = {"task": task, "mean": agent.an.mean.numpy(),
            "std": (agent.an.var.sqrt() + 1e-2).numpy()}
    for i, layer in enumerate(agent.actor[::2]):
        data[f"w{i}"] = layer.weight.detach().numpy()
        data[f"b{i}"] = layer.bias.detach().numpy()
    if script:
        data |= {"rows": script.rows.astype(np.float32), "ends": script.ends}
    np.savez_compressed(path, **data)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("task", choices=("walk", "getup"))
    p.add_argument("--envs", type=int, default=1024)
    p.add_argument("--iterations", type=int, default=1000)
    p.add_argument("--horizon", type=int, default=24)
    p.add_argument("--threads", type=int, default=4)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--resume", type=Path)
    p.add_argument("--std", type=float, default=0.5, help="initial exploration")
    p.add_argument("--anneal", type=int, default=0,
                   help="iterations over which to shrink exploration to 0.06, so that the "
                        "policy does not come to rely on its own noise")
    p.add_argument("--spread", type=float, default=1.0, help="scale of the physics randomization")
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    out = a.out or Path("runs") / a.task
    out.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(a.seed)
    torch.set_num_threads(a.threads)
    env = Batch(a.task, a.envs, a.seed, a.threads, spread=a.spread)
    o, c = map(torch.from_numpy, env.obs())
    agent = Agent(c.shape[1])
    torch.nn.init.constant_(agent.logstd, np.log(a.std))
    lr, first = 1e-3, 0
    pi_params = [*agent.actor.parameters(), agent.logstd]
    opt = torch.optim.Adam([{"params": pi_params}, {"params": agent.critic.parameters(), "lr": 5e-4}], lr)
    if a.resume:
        ck = torch.load(a.resume)
        agent.load_state_dict(ck["agent"])
        opt.load_state_dict(ck["opt"])
        lr, first = ck["lr"], ck["it"] + 1
    if a.anneal:
        agent.logstd.data.fill_(np.log(0.2))
    T, n, gamma, lam = a.horizon, a.envs, 0.99, 0.95
    length, ret = np.zeros(n), np.zeros(n)
    began = time.time()
    for it in range(first, a.iterations):
        env.smooth = np.interp(it, [200, 800], [1, 4])
        if a.anneal:
            top = np.interp(it - first, [0, a.anneal], [np.log(0.2), np.log(0.06)])
            agent.logstd.data.clamp_(max=float(top))
        O, C, A, L, R, D, V, M, S = ([] for _ in range(9))
        ends, raw = [], []
        with torch.no_grad():
            for _ in range(T):
                dist = agent.dist(o)
                act = dist.sample()
                v = agent.value(c)
                rew, done, timeout = env.step(act.numpy())
                length += 1
                ret += rew
                raw.append(rew.mean())
                rew = rew * 0.1  # keeps the value targets around 1 to 20
                # Time limits are not failures: bootstrap from the final state.
                if timeout.any():
                    final = agent.value(torch.from_numpy(env.obs()[1])).numpy()
                    rew = rew + gamma * final * timeout
                over = done | timeout
                for j in np.flatnonzero(over):
                    ends.append((length[j], ret[j]))
                length[over] = ret[over] = 0
                O.append(o); C.append(c); A.append(act); V.append(v)
                L.append(dist.log_prob(act).sum(-1)); M.append(dist.mean); S.append(dist.stddev)
                R.append(torch.from_numpy(rew)); D.append(torch.from_numpy(over).float())
                env.reset(over)
                o, c = map(torch.from_numpy, env.obs())
            nxt, adv, G = agent.value(c), 0, []
            for t in reversed(range(T)):
                delta = R[t] + gamma * nxt * (1 - D[t]) - V[t]
                adv = delta + gamma * lam * (1 - D[t]) * adv
                G.append(adv)
                nxt = V[t]
            O, C, A, L, V, M, S = (torch.cat(x) for x in (O, C, A, L, V, M, S))
            G = torch.cat(G[::-1])
            target = G + V
            G = (G - G.mean()) / (G.std() + 1e-8)
            if it < 1000:
                agent.an.update(O)
                agent.an.update(O[:, agent.oi] * agent.os)
                agent.cn.update(C)
        for _ in range(4):
            for idx in torch.randperm(T * n).chunk(4):
                dist = agent.dist(O[idx])
                ratio = (dist.log_prob(A[idx]).sum(-1) - L[idx]).clamp(-10, 10).exp()
                g = G[idx]
                pi = -torch.min(ratio * g, ratio.clamp(0.8, 1.2) * g).mean()
                vf = (agent.value(C[idx]) - target[idx]).pow(2).mean()
                loss = pi + vf - (0 if a.anneal else 0.003) * dist.entropy().sum(-1).mean()
                opt.zero_grad()
                loss.backward()
                # Separate limits: value errors must not change the size of policy steps.
                nn.utils.clip_grad_norm_(pi_params, 1.0)
                nn.utils.clip_grad_norm_(agent.critic.parameters(), 1.0)
                with torch.no_grad():
                    mu, sd = dist.mean, dist.stddev
                    m0, s0 = M[idx], S[idx]
                    kl = ((sd / s0).log() + (s0**2 + (mu - m0) ** 2) / (2 * sd**2) - 0.5).sum(-1).mean()
                    lr = float(np.clip(lr / 1.3 if kl > 0.02 else lr * 1.3 if kl < 0.005 else lr, 5e-5, 2e-3))
                    opt.param_groups[0]["lr"] = lr
                opt.step()
        if it % 20 == 0 or it == a.iterations - 1:
            e = np.mean(ends, 0) if ends else (0, 0)
            info = f"{it:5d} len {e[0]:6.1f} ret {e[1]:7.2f} rew {np.mean(raw):.3f}"
            if a.task == "walk":
                err = np.abs(env.vel - env.cmd).mean(0)
                info += f" err {err[0]:.3f} {err[1]:.3f} {err[2]:.2f}"
            else:
                r = np.round(env.rate * 9).astype(int).astype(str)
                info += f" random {env.rate[0]:.2f} front {''.join(r[1:22])} back {''.join(r[22:])}"
            print(f"{info} std {agent.logstd.exp().mean():.2f} lr {lr:.1e} {time.time() - began:.0f}s", flush=True)
            torch.save({"agent": agent.state_dict(), "opt": opt.state_dict(), "lr": lr, "it": it, "task": a.task}, out / "last.pt")
            export(agent, a.task, out / "policy.npz", getattr(env, "script", None))


if __name__ == "__main__":
    main()
