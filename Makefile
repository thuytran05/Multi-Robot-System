# ==============================================================================
# warehouse_amr_system - Operations & Development Makefile
# Compose Project: warehouse_amr_system (strictly isolated from host projects)
# ==============================================================================

SHELL := /bin/bash
COMPOSE := docker compose --env-file .env -f docker/compose.yaml
COMPOSE_GPU := docker compose --env-file .env -f docker/compose.yaml -f docker/compose.gpu.yaml
COMPOSE_GUI := docker compose --env-file .env -f docker/compose.yaml -f docker/compose.gui.yaml

FLEET_PROFILE ?= standard_5
WAREHOUSE_LAYOUT ?= auto
SIM_ENGINE ?= gazebo
SIM_HEADLESS ?= true
TASK_SEED ?= 42

.PHONY: help check-env check-gpu init build build-ros up up-gpu up-gui down restart logs \
        demo-1 demo-5 demo-1-gpu demo-5-gpu demo-1-gui demo-5-gui \
        scale-10 scale-20 scale-10-gpu scale-20-gpu start-sim start-rmf stop-sim \
        validate-tf test benchmark clean-project

help:
	@echo "warehouse_amr_system Makefile targets:"
	@echo "  make check-env       - Read-only host environment & port check"
	@echo "  make check-gpu       - Read-only NVIDIA GPU, Docker runtime, OpenGL & X11 check"
	@echo "  make init            - Create .env from .env.example (if missing)"
	@echo "  make build           - Build all Docker images (ROS 2 Jazzy + Frontend)"
	@echo "  make build-ros       - Build ROS 2 workspace inside warehouse_amr_ros"
	@echo "  make up              - Start isolated Docker stack (CPU-compatible headless)"
	@echo "  make up-gpu          - Start stack with NVIDIA GPU headless EGL acceleration"
	@echo "  make up-gui          - Start stack with NVIDIA GPU + X11 Gazebo GUI"
	@echo "  make down            - Stop ONLY warehouse_amr_system containers"
	@echo "  make restart         - Cleanly restart warehouse_amr_system services"
	@echo "  make demo-1          - Run 1-robot Gazebo + RMF + Dashboard (CPU headless)"
	@echo "  make demo-5          - Run 5-robot Gazebo + RMF + Dashboard (CPU headless)"
	@echo "  make demo-1-gpu      - Run 1-robot Gazebo + RMF (NVIDIA GPU headless EGL)"
	@echo "  make demo-5-gpu      - Run 5-robot Gazebo + RMF (NVIDIA GPU headless EGL)"
	@echo "  make demo-1-gui      - Run 1-robot Gazebo 3D GUI + RMF (NVIDIA GPU + X11)"
	@echo "  make demo-5-gui      - Run 5-robot Gazebo 3D GUI + RMF (NVIDIA GPU + X11)"
	@echo "  make scale-10        - Run 10-robot scale test (SIM_ENGINE=gazebo|lightweight)"
	@echo "  make scale-10-gpu    - Run 10-robot Gazebo scale test on NVIDIA GPU headless"
	@echo "  make scale-20        - Run 20-robot scale test (SIM_ENGINE=gazebo|lightweight)"
	@echo "  make scale-20-gpu    - Run 20-robot Gazebo scale test on NVIDIA GPU headless"
	@echo "  make validate-tf     - Run TF consistency validator inside container"
	@echo "  make test            - Run automated ROS 2, backend, and frontend test suites"
	@echo "  make benchmark       - Run reproducible multi-robot benchmark suite"
	@echo "  make logs            - Tail container logs"
	@echo "  make clean-project   - Remove ONLY warehouse_amr_system containers, network & volumes"

check-env:
	@bash scripts/check_environment.sh

check-gpu:
	@bash scripts/check_gpu.sh

init:
	@if [ ! -f .env ]; then cp .env.example .env && echo "Created .env from .env.example"; else echo ".env already exists"; fi

build: init
	$(COMPOSE) build

build-ros:
	$(COMPOSE) exec -T amr_ros bash -c "source /opt/ros/jazzy/setup.bash && cd /workspace/ros2_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"

up: init
	$(COMPOSE) up -d
	@echo "Stack started (CPU headless). Backend: http://127.0.0.1:$${BACKEND_PORT:-18080}/api/health | Dashboard: http://127.0.0.1:$${FRONTEND_PORT:-15173}"

up-gpu: init
	@if command -v nvidia-smi >/dev/null 2>&1 && docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -qi nvidia; then \
		$(COMPOSE_GPU) up -d; \
		echo "Stack started (NVIDIA GPU headless EGL). Backend: http://127.0.0.1:$${BACKEND_PORT:-18080}/api/health | Dashboard: http://127.0.0.1:$${FRONTEND_PORT:-15173}"; \
	else \
		echo "[WARN] NVIDIA GPU / Docker runtime unavailable -> falling back cleanly to CPU headless ('make up')."; \
		$(COMPOSE) up -d; \
	fi

up-gui: init
	@if command -v nvidia-smi >/dev/null 2>&1 && docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -qi nvidia; then \
		XAUTH_PATH="$${XAUTHORITY:-/run/user/$$(id -u)/gdm/Xauthority}"; \
		if [ ! -r "$$XAUTH_PATH" ]; then XAUTH_PATH="$$(ls /run/user/$$(id -u)/.mutter-Xwaylandauth.* 2>/dev/null | head -n1 || echo /tmp/.X11-unix)"; fi; \
		XAUTHORITY="$$XAUTH_PATH" DISPLAY="$${DISPLAY:-:1}" $(COMPOSE_GUI) up -d; \
		echo "Stack started (NVIDIA GPU + X11 GUI, DISPLAY=$${DISPLAY:-:1}, XAUTHORITY=$$XAUTH_PATH)."; \
	else \
		echo "[WARN] NVIDIA GPU runtime unavailable -> falling back to CPU headless ('make up')."; \
		$(COMPOSE) up -d; \
	fi

down:
	$(COMPOSE) down

restart:
	$(COMPOSE) down
	$(COMPOSE) up -d

start-sim:
	$(COMPOSE) exec -d amr_ros bash -c "mkdir -p /workspace/benchmarks/logs && source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && ros2 launch amr_bringup warehouse_system.launch.py fleet_profile:=$(FLEET_PROFILE) warehouse_layout:=$(WAREHOUSE_LAYOUT) sim_engine:=$(SIM_ENGINE) headless:=$(SIM_HEADLESS) task_seed:=$(TASK_SEED) > /workspace/benchmarks/logs/sim_launch.log 2>&1"
	@echo "Launched warehouse_system (profile=$(FLEET_PROFILE), layout=$(WAREHOUSE_LAYOUT), engine=$(SIM_ENGINE), headless=$(SIM_HEADLESS))."

stop-sim:
	-$(COMPOSE) exec -T amr_ros python3 /workspace/scripts/stop_sim.py

demo-1: up build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=dev_1 SIM_ENGINE=gazebo SIM_HEADLESS=$(SIM_HEADLESS)

demo-5: up build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=standard_5 SIM_ENGINE=gazebo SIM_HEADLESS=$(SIM_HEADLESS)

demo-1-gpu: up-gpu build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=dev_1 SIM_ENGINE=gazebo SIM_HEADLESS=true

demo-5-gpu: up-gpu build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=standard_5 SIM_ENGINE=gazebo SIM_HEADLESS=true

demo-1-gui: up-gui build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=dev_1 SIM_ENGINE=gazebo SIM_HEADLESS=false

demo-5-gui: up-gui build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=standard_5 SIM_ENGINE=gazebo SIM_HEADLESS=false

scale-10: up build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=scale_10 SIM_ENGINE=$(SIM_ENGINE) SIM_HEADLESS=true

scale-10-gpu: up-gpu build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=scale_10_large WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=true

scale-20: up build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=stress_20 SIM_ENGINE=$(SIM_ENGINE) SIM_HEADLESS=true

scale-20-gpu: up-gpu build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=stress_20_large WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=true

validate-tf:
	$(COMPOSE) exec -T amr_ros bash -c "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 /workspace/scripts/validate_tf.py --profile $(FLEET_PROFILE)"

test:
	$(COMPOSE) exec -T amr_ros bash -c "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && cd /workspace && pytest -v tests/"

benchmark:
	$(COMPOSE) exec -T amr_ros bash -c "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 /workspace/scripts/run_benchmark.py --seed $(TASK_SEED)"

logs:
	$(COMPOSE) logs -f --tail=100

clean-project:
	$(COMPOSE) down -v --remove-orphans
	@echo "Removed ONLY warehouse_amr_system containers, network, and volumes."
