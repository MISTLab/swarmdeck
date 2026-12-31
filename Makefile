# SwarmDeck: local development, ARGoS simulation, and fleet operations.
.DEFAULT_GOAL := help

export COMPOSE_PROJECT ?= swarmdeck
SCENARIO ?= default
RENDER ?= software
ODOMETRY ?= fast_livo2
ROBOT_POSES ?= cslam
DETECTOR ?= 0
TARGETS ?= 10
EXPLORE ?= 0
SIM_ARGS ?=
ROBOT ?= all
DEPLOY_ARGS ?=
N ?= 4
LOCAL_MODEL ?= qwen3.5:9b-q4_K_M
VISUAL_CONFIG ?= configs/4robot.yaml
PYTHON ?= $(if $(wildcard server/.venv/bin/python),server/.venv/bin/python,python3)

export SSH_AUTH_SOCK_REAL ?= $(shell readlink -f $${SSH_AUTH_SOCK:-/dev/null} 2>/dev/null || echo /dev/null)
# Compose interpolates every service, even when the target starts no peers.
# Non-simulation commands can use an empty peer list. The simulation launcher
# always supplies its own mission and the ordered names from its fleet config.
SIM_ENV_FILE ?= sessions/simulation-reset$(if $(filter-out 0,$(SWARMDECK_SIM_SLOT)),-slot$(SWARMDECK_SIM_SLOT))/deployment.env
NO_PEERS = SWARMDECK_PEER_NAMES="$${SWARMDECK_PEER_NAMES:-[]}"
MISSION = SWARMDECK_MISSION_ID="$${SWARMDECK_MISSION_ID:-$$(python3 -c 'import uuid; print(uuid.uuid4())')}"
COMPOSE_BASE = docker compose -p "$(COMPOSE_PROJECT)"
COMPOSE ?= $(NO_PEERS) $(if $(wildcard $(SIM_ENV_FILE)),,$(MISSION)) $(COMPOSE_BASE) \
          $(if $(wildcard $(SIM_ENV_FILE)),--env-file "$(SIM_ENV_FILE)") -f deploy/compose/docker-compose.yml
# The operator stack must never inherit simulation-reset/deployment.env.
ZENOH_COMPOSE ?= -p "$(COMPOSE_PROJECT)" -f deploy/compose/docker-compose.yml -f deploy/compose/docker-compose.zenoh.yml
DEPLOY_COMPOSE ?= $(NO_PEERS) $(MISSION) docker compose $(ZENOH_COMPOSE)
SIM = ./scripts/sim-up --scenario "$(SCENARIO)" --render "$(RENDER)" --odometry "$(ODOMETRY)" \
      --robot-poses "$(ROBOT_POSES)" --targets "$(TARGETS)" --explore "$(EXPLORE)" \
      $(if $(filter 1 true yes on,$(DETECTOR)),--detector,--no-detector)
CLEANENV = env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH

.PHONY: help install install-ui install-server install-agent \
        ui ui-build server mock demo build-server up-server down-server \
        build-mock up-mock down-mock build-sim up-sim down-sim \
        build-argos down-argos up-argos up-argos-gpu up-argos-dri up-argos-dev \
        up-argos-bistro up-argos-bistro-gpu up-argos-bistro-dri \
        up-argos-subt up-argos-subt-gpu up-argos-subt-dri docker-up-gpu \
        build-deploy up-deploy down-deploy deploy up-agent down-agent \
        local-ai-up local-ai-pull local-ai-shadow local-ai-eval local-ai-down \
        docker-down docker-logs docker-ps docker-purge docker-test docker-test-launch \
        test test-server test-agent test-ui visual-test visual-test-bistro visual-test-subt sim tunnel clean

help: ## Show commands and common options
	@awk 'BEGIN {FS = ":.*## "} /^[a-z][a-z0-9-]*:.*## / {printf "  make %-20s %s\n", $$1, $$2}' $(MAKEFILE_LIST)
	@printf '\nSimulation: SCENARIO=default|bistro|subt_finals|subt_cave|subt_urban|3robot|path.yaml RENDER=software|gpu|dri\n'
	@printf '            ODOMETRY=fast_livo2|drift TARGETS=10 EXPLORE=0 DETECTOR=0 ROBOT_POSES=cslam|ground_truth\n'
	@printf '            SIM_ARGS="--dry-run" or "--no-build"\n'
	@printf 'Shortcuts:  up-argos[-bistro|-subt][-gpu|-dri], up-argos-dev, down-argos\n'
	@printf 'Deployment: ROBOT=botman DEPLOY_ARGS="--dry-run"\n'
	@printf 'Other:      N=4 LOCAL_MODEL=<model> VISUAL_CONFIG=configs/4robot_bistro.yaml\n'

# Local development
install: install-ui install-server ## Install UI and server dependencies

install-ui: ## Install locked UI dependencies
	cd ui && npm ci

install-server: ## Install the server, protocol, and adapter test dependencies
	cd server && $(CLEANENV) python3 -m venv .venv && $(CLEANENV) .venv/bin/pip install -q -e "../adapters/protocol" -e ".[dev,adapter-tests]"

install-agent: ## Install Cortex and test dependencies in agent/.venv
	cd agent && $(CLEANENV) python3 -m venv .venv && $(CLEANENV) .venv/bin/pip install -q -e ".[dev]"

ui: ## Run the UI dev server on :5173
	cd ui && npm run dev

ui-build: ## Build the production UI
	cd ui && npm run build

server: ## Run the fleet server on :8080
	cd server && $(CLEANENV) .venv/bin/python -m swarmdeck_server

mock: ## Run a synthetic fleet (N=4)
	cd adapters/adapter_mock && $(CLEANENV) ../../server/.venv/bin/python mock_adapter.py --robots $(N)

demo: ## Run local server, mock fleet, and UI together
	@$(MAKE) -j3 server mock ui

# Docker services
build-server: ## Build server and UI images without starting them
	$(COMPOSE) build server ui

up-server: ## Start server and UI
	$(COMPOSE) up --build -d server ui

down-server: ## Stop and remove server and UI containers
	$(COMPOSE) stop server ui
	$(COMPOSE) rm -f server ui

build-mock: ## Build the synthetic adapter image
	$(COMPOSE) --profile mock build mock

up-mock: ## Start the synthetic adapter and its dependencies
	MOCK_ROBOTS="$(N)" $(COMPOSE) --profile mock up --build -d mock

down-mock: ## Stop and remove the synthetic adapter
	$(COMPOSE) --profile mock stop mock
	$(COMPOSE) --profile mock rm -f mock

# The launcher owns service selection, reset supervision, slots and epochs.
build-sim: ## Build the selected ARGoS stack without starting it
	$(SIM) --build-only $(SIM_ARGS)

up-sim: ## Start ARGoS (SCENARIO, RENDER, ODOMETRY, SIM_ARGS)
	$(SIM) $(SIM_ARGS)

down-sim: ## Stop the saved ARGoS stack and supervisor, keeping volumes
	./scripts/sim-up --down $(SIM_ARGS)

# Retain the public shortcuts while using the same flags and safety checks.
build-argos: build-sim
down-argos: down-sim
up-argos: up-sim
up-argos-gpu up-argos-bistro-gpu up-argos-subt-gpu: RENDER = gpu
up-argos-dri up-argos-bistro-dri up-argos-subt-dri up-argos-dev: RENDER = dri
up-argos-bistro up-argos-bistro-gpu up-argos-bistro-dri: SCENARIO = bistro
up-argos-subt up-argos-subt-gpu up-argos-subt-dri: SCENARIO = subt_finals
up-argos-dev: SCENARIO = 3robot
up-argos-dev: ODOMETRY = drift
up-argos-gpu up-argos-dri up-argos-dev: up-sim
up-argos-bistro up-argos-bistro-gpu up-argos-bistro-dri: up-sim
up-argos-subt up-argos-subt-gpu up-argos-subt-dri: up-sim
docker-up-gpu: up-argos-gpu

# Physical fleet deployment
build-deploy: ## Build operator server and UI images
	$(DEPLOY_COMPOSE) build server ui

up-deploy: ## Start operator services and the Zenoh router
	SWARMDECK_CONFIG=/app/configs/hardware_fleet.yaml \
	  $(DEPLOY_COMPOSE) up --build -d server ui mediamtx zenoh-router

down-deploy: ## Stop the operator deployment stack
	$(DEPLOY_COMPOSE) down

deploy: ## Deploy over SSH (ROBOT=all or a profile, DEPLOY_ARGS)
	./scripts/deploy $(ROBOT) $(DEPLOY_ARGS)

# Optional Cortex and local model evaluation
up-agent: ## Start the opt-in Cortex service
	$(COMPOSE) --profile agent up --build -d agent

down-agent: ## Stop and remove Cortex
	$(COMPOSE) --profile agent stop agent
	$(COMPOSE) --profile agent rm -f agent

local-ai-up: ## Start the optional Ollama service
	$(COMPOSE) --profile local-ai up -d ollama

local-ai-pull: local-ai-up ## Download LOCAL_MODEL into Ollama
	$(COMPOSE) --profile local-ai exec ollama ollama pull $(LOCAL_MODEL)

local-ai-shadow: local-ai-pull ## Start Cortex with a tool-free Ollama shadow planner
	$(COMPOSE) --profile agent build agent
	CORTEX_SHADOW_PLANNER=true \
	  CORTEX_PLANNER_PROVIDER=ollama \
	  CORTEX_PLANNER_MODEL=$(LOCAL_MODEL) \
	  $(COMPOSE) --profile agent --profile local-ai up -d --no-deps agent

local-ai-eval: local-ai-shadow ## Run planner evaluations against LOCAL_MODEL
	$(COMPOSE) --profile agent --profile local-ai exec -T agent \
	  python /app/agent/evals/run_planner_eval.py --model $(LOCAL_MODEL)

local-ai-down: ## Stop Ollama
	$(COMPOSE) --profile local-ai stop ollama

# Stack inspection and teardown
# For a simulation, run down-sim first so the host supervisor also exits.
docker-down: ## Stop the project stack, keeping volumes and images
	$(COMPOSE) --profile '*' down

docker-logs: ## Follow project container logs
	$(COMPOSE) --profile '*' logs -f

docker-ps: ## Show project containers
	$(COMPOSE) --profile '*' ps

docker-purge: ## DESTRUCTIVE: remove project containers, volumes, and local images
	$(COMPOSE) --profile '*' down --rmi local --volumes --remove-orphans

# Validation
# These checkout contracts are intentionally absent from the runtime image.
# Do not use the live Compose service's writable sessions or scripts mounts.
SERVER_TEST_INPUTS := Makefile pytest.ini deploy ui/src ui/package.json tests/deployment
docker-test: ## Run server tests in an untagged, network-isolated server image
	@image=$$(docker build --quiet -f deploy/docker/Dockerfile.server .) && \
	  docker run --rm --network none --cap-drop ALL --security-opt no-new-privileges:true \
	    $(foreach path,$(SERVER_TEST_INPUTS),--mount "type=bind,src=$(CURDIR)/$(path),dst=/app/$(path),readonly") \
	    "$$image" python -m pytest /app/server/tests -q

docker-test-launch: ## Validate ROS launch files in the simulation image
	$(COMPOSE) --profile argos build sim
	$(COMPOSE) --profile argos run --rm --no-deps --entrypoint bash sim -lc \
	  'source /opt/ros/jazzy/setup.bash && source /app/swarmdeck_ros/install/setup.bash && \
	   cd /app && python3 -m pytest swarmdeck_ros/src/swarmdeck_bringup/test -q'

test: ## Run server/adapter, Cortex, and UI checks
	$(MAKE) test-server
	$(MAKE) test-agent
	$(MAKE) test-ui

test-server: ## Run ROS-free Python checks; report unavailable asset/ROS checks
	$(CLEANENV) server/.venv/bin/python -m pytest -q -rs

test-agent: ## Run Cortex tests without live providers or robots
	cd agent && $(CLEANENV) .venv/bin/python -m pytest tests/ -q

test-ui: ## Check Svelte, dashboard regressions, and the paired IDEaS station
	cd ui && npm run check
	cd ui && npm test
	node --experimental-strip-types --test scripts/test-ideas.mjs scripts/test-conditions.mjs \
	  scripts/test-map-audit.mjs scripts/test-review.mjs scripts/test-capture.mjs
	$(CLEANENV) PYTHON="$(PYTHON)" node --experimental-strip-types scripts/test-station.mjs

visual-test: ## Capture ARGoS sensors using VISUAL_CONFIG (requires host simulator)
	python3 tests/integration/run_visual_test.py --config "$(VISUAL_CONFIG)"

visual-test-bistro: VISUAL_CONFIG = configs/4robot_bistro.yaml
visual-test-subt: VISUAL_CONFIG = configs/4robot_subt_finals.yaml
visual-test-bistro visual-test-subt: visual-test

RUNTIME_DIR ?= /tmp/swarmdeck
sim: ## Launch the local ROS simulation (requires a built ROS workspace)
	mkdir -p "$(RUNTIME_DIR)"
	cd swarmdeck_ros && . install/setup.sh && \
	  ros2 launch swarmdeck_bringup session.launch.py \
	    sim_backend:=argos launch_argos:=true runtime_dir:="$(RUNTIME_DIR)"

tunnel: ## Run the SSH tunnel helper
	./scripts/tunnel.sh

clean: ## Remove local build outputs and dependency environments; keep Docker data
	rm -rf ui/node_modules ui/dist server/.venv agent/.venv \
	  swarmdeck_ros/build swarmdeck_ros/install swarmdeck_ros/log argos/build
