FROM python:3.12-slim-bookworm
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1
RUN apt-get update && apt-get install -y --no-install-recommends \
    ffmpeg libglfw3 libgl1 libglx-mesa0 libgl1-mesa-dri libegl1 libegl-mesa0 \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /work/simulation
COPY requirements.txt ./
RUN pip install --no-cache-dir -r requirements.txt
CMD ["python", "run.py", "stand"]
