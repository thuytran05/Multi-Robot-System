# ==============================================================================
# warehouse_amr_system - Operations & Development Makefile
# Compose Project: warehouse_amr_system (strictly isolated from host projects)
# Operational Scope (Phase 7.3): 5-Robot Full-Physics Gazebo on warehouse_large (36m x 24m)
#                                + 1-Robot Debug Profile
# ==============================================================================

SHELL := /bin/bash
COMPOSE := docker compose --env-file .env -f docker/compose.yaml
COMPOSE_GPU := docker compose --env-file .env -f docker/compose.yaml -f docker/compose.gpu.yaml
COMPOSE_GUI := docker compose --env-file .env -f docker/compose.yaml -f docker/compose.gui.yaml

FLEET_PROFILE ?= standard_5
WAREHOUSE_LAYOUT ?= warehouse_large
SIM_ENGINE ?= gazebo
SIM_HEADLESS ?= true
TASK_SEED ?= 42
ENABLE_PEDESTRIAN ?= true
GUI_QUALITY ?= balanced
CONTROLLER_TYPE ?= mppi
PLANNER_TYPE ?= navfn
ENABLE_RMF ?= false
NAVIGATION_MODE ?= nav2_native
FRESH ?= 0
TEST_SCENARIO ?= standard

.PHONY: help check-env check-gpu init build build-ros build-frontend up up-gpu up-gui down restart logs \
        run gui gui-stop reset-sim stop status test-3 test-5 test-10 test-summary \
        demo-1 demo-5 demo-1-gpu demo-5-gpu demo-1-gui demo-5-gui gazebo-gui gazebo-gui-stop \
        start-sim stop-sim validate-tf test benchmark clean-project

help:
	@echo "warehouse_amr_system Makefile targets (Default Map: warehouse_large 36m x 24m):"
	@echo "  --- Quick Manual Operations & Testing Toolkit (Phase 7.9 Nav2-Native) ---"
	@echo "  make run             - Start 5-robot GPU headless (Nav2-native: NavFn A* + MPPI, ZERO RMF)"
	@echo "  make gui             - Attach Gazebo 3D GUI to running simulation (no sim restart)"
	@echo "  make gui-stop        - Close ONLY Gazebo GUI (simulation & tasks keep running)"
	@echo "  make reset-sim       - Safely reset simulation (stop + clean restart 5-robot GPU headless)"
	@echo "  make stop            - Stop ONLY simulation processes (containers remain up)"
	@echo "  make status          - Show live system, robot, docking, task, safety & CPU/RAM/RTF status"
	@echo "  make test-3          - Run 3 seeded orders on running sim (use FRESH=1 for clean reset)"
	@echo "  make test-5          - Run 5 seeded orders on running sim (use FRESH=1 for clean reset)"
	@echo "  make test-10         - Run 10 seeded orders on running sim (use FRESH=1 for clean reset)"
	@echo "  make test-summary    - Print summary of recent manual test runs (benchmarks/manual_runs/)"
	@echo "  --- Build, Stack & Legacy Targets ---"
	@echo "  make check-env       - Read-only host environment & port check"
	@echo "  make check-gpu       - Read-only NVIDIA GPU, Docker runtime, OpenGL & X11 check"
	@echo "  make init            - Create .env from .env.example (if missing)"
	@echo "  make build           - Build all Docker images (ROS 2 Jazzy + Frontend)"
	@echo "  make build-ros       - Build ROS 2 workspace inside warehouse_amr_ros"
	@echo "  make build-frontend  - Rebuild & redeploy ONLY warehouse_amr_frontend container"
	@echo "  make up              - Start isolated Docker stack (CPU-compatible headless)"
	@echo "  make up-gpu          - Start stack with NVIDIA GPU headless EGL acceleration"
	@echo "  make up-gui          - Start stack with NVIDIA GPU + X11 Gazebo GUI"
	@echo "  make down            - Stop ONLY warehouse_amr_system containers"
	@echo "  make restart         - Cleanly restart warehouse_amr_system services"
	@echo "  make demo-1          - Run 1-robot debug Gazebo + RMF (CPU headless, 36x24m)"
	@echo "  make demo-1-gpu      - Run 1-robot debug Gazebo + RMF (NVIDIA GPU headless, 36x24m)"
	@echo "  make demo-1-gui      - Run 1-robot debug Gazebo 3D GUI + RMF (NVIDIA GPU, 36x24m)"
	@echo "  make demo-5          - Run 5-robot Gazebo + RMF (CPU headless fallback, 36x24m)"
	@echo "  make demo-5-gpu      - Run 5-robot Gazebo Server + RMF (NVIDIA GPU headless, GUI attachable)"
	@echo "  make demo-5-gui      - Run 5-robot Gazebo Server + Familiar GUI (NVIDIA GPU, 36x24m)"
	@echo "  make gazebo-gui      - Alias for 'make gui'"
	@echo "  make gazebo-gui-stop - Alias for 'make gui-stop'"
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

build-frontend: init
	$(COMPOSE) up -d --build --no-deps amr_frontend
	@echo "Rebuilt and restarted warehouse_amr_frontend at http://127.0.0.1:$${FRONTEND_PORT:-15173}"

up: init
	-$(MAKE) stop-sim
	$(COMPOSE) up -d
	@echo "Stack started (CPU headless). Backend: http://127.0.0.1:$${BACKEND_PORT:-18080}/api/health | Dashboard: http://127.0.0.1:$${FRONTEND_PORT:-15173}"

up-gpu: init
	-$(MAKE) stop-sim
	@if command -v nvidia-smi >/dev/null 2>&1 && docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -qi nvidia; then \
		XAUTH_PATH="$${XAUTHORITY:-/run/user/$$(id -u)/gdm/Xauthority}"; \
		if [ ! -r "$$XAUTH_PATH" ]; then XAUTH_PATH="$$(ls /run/user/$$(id -u)/.mutter-Xwaylandauth.* 2>/dev/null | head -n1 || echo /tmp/.X11-unix)"; fi; \
		XAUTHORITY="$$XAUTH_PATH" DISPLAY="$${DISPLAY:-:1}" $(COMPOSE_GPU) up -d; \
		echo "Stack started (NVIDIA GPU headless server + runtime GUI attachable). Backend: http://127.0.0.1:$${BACKEND_PORT:-18080}/api/health | Dashboard: http://127.0.0.1:$${FRONTEND_PORT:-15173}"; \
	else \
		echo "[WARN] NVIDIA GPU / Docker runtime unavailable -> falling back cleanly to CPU headless ('make up')."; \
		$(COMPOSE) up -d; \
	fi

up-gui: init
	-$(MAKE) stop-sim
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
	-$(MAKE) stop-sim
	$(COMPOSE) down

restart:
	-$(MAKE) stop-sim
	$(COMPOSE) down
	$(COMPOSE) up -d

start-sim:
	@GUI_CFG="/workspace/config/gazebo/gui_$(GUI_QUALITY).config"; \
	$(COMPOSE) exec -d amr_ros bash -c "mkdir -p /workspace/benchmarks/logs && source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && ros2 launch amr_bringup warehouse_system.launch.py fleet_profile:=$(FLEET_PROFILE) warehouse_layout:=$(WAREHOUSE_LAYOUT) sim_engine:=$(SIM_ENGINE) headless:=$(SIM_HEADLESS) task_seed:=$(TASK_SEED) enable_rmf:=$(ENABLE_RMF) enable_dynamic_pedestrian:=$(ENABLE_PEDESTRIAN) gui_config:=$$GUI_CFG controller_type:=$(CONTROLLER_TYPE) planner_type:=$(PLANNER_TYPE) navigation_mode:=$(NAVIGATION_MODE) > /workspace/benchmarks/logs/sim_launch.log 2>&1"
	@echo "Launched warehouse_system (profile=$(FLEET_PROFILE), layout=$(WAREHOUSE_LAYOUT), engine=$(SIM_ENGINE), headless=$(SIM_HEADLESS), rmf=$(ENABLE_RMF), ctrl=$(CONTROLLER_TYPE), planner=$(PLANNER_TYPE), nav=$(NAVIGATION_MODE), pedestrian=$(ENABLE_PEDESTRIAN))."

stop-sim:
	@if docker ps --format '{{.Names}}' | grep -qx "$${AMR_RESOURCE_PREFIX:-warehouse_amr}_ros"; then \
		$(COMPOSE) exec -T amr_ros python3 /workspace/scripts/stop_sim.py || true; \
	fi

# --- Phase 7.8.1 Short Manual Testing Toolkit (zero forced ROS rebuilds) ---
run: init
	@if ! docker ps --format '{{.Names}}' | grep -qx "$${AMR_RESOURCE_PREFIX:-warehouse_amr}_ros"; then \
		$(MAKE) up-gpu; \
	fi
	@if ! docker exec "$${AMR_RESOURCE_PREFIX:-warehouse_amr}_ros" test -f /workspace/ros2_ws/install/setup.bash; then \
		$(MAKE) build-ros; \
	fi
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=standard_5 WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=true

gui: gazebo-gui

gui-stop: gazebo-gui-stop

stop: stop-sim

reset-sim: stop-sim
	$(MAKE) start-sim FLEET_PROFILE=standard_5 WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=true

status:
	@python3 scripts/manual_test.py status

test-3:
	@python3 scripts/manual_test.py run --count 3 --seed $(TASK_SEED) --scenario $(TEST_SCENARIO) --mode $$( [ "$(FRESH)" = "1" ] && echo fresh || echo inject )

test-5:
	@python3 scripts/manual_test.py run --count 5 --seed $(TASK_SEED) --scenario $(TEST_SCENARIO) --mode $$( [ "$(FRESH)" = "1" ] && echo fresh || echo inject )

test-10:
	@python3 scripts/manual_test.py run --count 10 --seed $(TASK_SEED) --scenario $(TEST_SCENARIO) --mode $$( [ "$(FRESH)" = "1" ] && echo fresh || echo inject )

test-summary:
	@python3 scripts/manual_test.py summary

demo-1: up build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=dev_1 WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=$(SIM_HEADLESS)

demo-5: up build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=standard_5 WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=$(SIM_HEADLESS)

demo-1-gpu: up-gpu build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=dev_1 WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=true

demo-5-gpu: up-gpu build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=standard_5 WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=true

demo-1-gui: up-gui build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=dev_1 WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=false

demo-5-gui: up-gui build-ros
	$(MAKE) stop-sim
	$(MAKE) start-sim FLEET_PROFILE=standard_5 WAREHOUSE_LAYOUT=warehouse_large SIM_ENGINE=gazebo SIM_HEADLESS=false

gazebo-gui:
	@bash scripts/gazebo_gui.sh start $(GUI_QUALITY)

gazebo-gui-stop:
	@bash scripts/gazebo_gui.sh stop

validate-tf:
	$(COMPOSE) exec -T amr_ros bash -c "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 /workspace/scripts/validate_tf.py --profile $(FLEET_PROFILE)"

test:
	$(COMPOSE) exec -T amr_ros bash -c "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && cd /workspace && pytest -v tests/"
	docker run --rm -v "$$PWD/frontend:/app" -w /app node:22-alpine node --experimental-strip-types --test src/utils/pathProjection.test.ts

benchmark:
	$(COMPOSE) exec -T amr_ros bash -c "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 /workspace/scripts/run_benchmark.py --seed $(TASK_SEED)"

scenario-1:
	python3 scripts/run_phase77_scenarios.py --scenario 1

scenario-2:
	python3 scripts/run_phase77_scenarios.py --scenario 2

scenario-3:
	python3 scripts/run_phase77_scenarios.py --scenario 3

scenario-4:
	python3 scripts/run_phase77_scenarios.py --scenario 4

scenario-5:
	python3 scripts/run_phase77_scenarios.py --scenario 5

scenario-6:
	python3 scripts/run_phase77_scenarios.py --scenario 6

scenarios-all:
	python3 scripts/run_phase77_scenarios.py --scenario all

bench-amr-vs-agv:
	python3 scripts/run_phase77_amr_vs_agv_bench.py

bench-controllers:
	python3 scripts/run_phase78_controller_bench.py

scenarios-78:
	python3 scripts/run_phase78_scenarios.py

bench-78-vs-77:
	python3 scripts/run_phase78_comparison_bench.py

uat-78-10task:
	python3 scripts/run_phase78_10task_uat.py

logs:
	$(COMPOSE) logs -f --tail=100

clean-project:
	-$(MAKE) stop-sim
	$(COMPOSE) down -v --remove-orphans
	@echo "Removed ONLY warehouse_amr_system containers, network, and volumes."
