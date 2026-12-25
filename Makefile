# ==============================================================================
# warehouse_amr_system - Operations & Development Makefile
# Compose Project: warehouse_amr_system (strictly isolated from host projects)
# ==============================================================================

SHELL := /bin/bash
COMPOSE := docker compose --env-file .env -f docker/compose.yaml
COMPOSE_GUI := docker compose --env-file .env -f docker/compose.yaml -f docker/compose.gui.yaml

FLEET_PROFILE ?= standard_5
WAREHOUSE_LAYOUT ?= auto
SIM_ENGINE ?= gazebo
SIM_HEADLESS ?= true
TASK_SEED ?= 42

.PHONY: help check-env init build build-ros up up-gui down restart logs \
        demo-1 demo-5 scale-10 scale-20 start-sim start-rmf stop-sim \
        validate-tf test benchmark clean-project

help:
	@echo "warehouse_amr_system Makefile targets:"
	@echo "  make check-env       - Read-only host environment & port check"
	@echo "  make init            - Create .env from .env.example (if missing)"
	@echo "  make build           - Build all Docker images (ROS 2 Jazzy + Frontend)"
	@echo "  make build-ros       - Build ROS 2 workspace inside warehouse_amr_ros"
	@echo "  make up              - Start isolated Docker stack (ROS + Backend + Dashboard)"
	@echo "  make up-gui          - Start stack with NVIDIA/X11 GUI overlay"
	@echo "  make down            - Stop ONLY warehouse_amr_system containers"
	@echo "  make restart         - Cleanly restart warehouse_amr_system services"
	@echo "  make demo-1          - Run 1-robot Gazebo + RMF + Dashboard demo"
	@echo "  make demo-5          - Run 5-robot Gazebo + RMF + Dashboard demo"
	@echo "  make scale-10        - Run 10-robot scale test (SIM_ENGINE=gazebo|lightweight)"
	@echo "  make scale-20        - Run 20-robot scale test (SIM_ENGINE=gazebo|lightweight)"
	@echo "  make validate-tf     - Run TF consistency validator inside container"
	@echo "  make test            - Run automated ROS 2, backend, and frontend test suites"
	@echo "  make benchmark       - Run reproducible multi-robot benchmark suite"
	@echo "  make logs            - Tail container logs"
	@echo "  make clean-project   - Remove ONLY warehouse_amr_system containers, network & volumes"

check-env:
	@bash scripts/check_environment.sh

init:
	@if [ ! -f .env ]; then cp .env.example .env && echo "Created .env from .env.example"; else echo ".env already exists"; fi

build: init
	$(COMPOSE) build

build-ros:
	$(COMPOSE) exec -T amr_ros bash -c "source /opt/ros/jazzy/setup.bash && cd /workspace/ros2_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"

up: init
	$(COMPOSE) up -d
	@echo "Stack started. Backend: http://127.0.0.1:$${BACKEND_PORT:-18080}/api/health | Dashboard: http://127.0.0.1:$${FRONTEND_PORT:-15173}"

up-gui: init
	$(COMPOSE_GUI) up -d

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

scale-10: up build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=scale_10 SIM_ENGINE=$(SIM_ENGINE) SIM_HEADLESS=true

scale-20: up build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=stress_20 SIM_ENGINE=$(SIM_ENGINE) SIM_HEADLESS=true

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
