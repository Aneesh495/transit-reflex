SHELL := /bin/sh
CARGO ?= cargo
NPM ?= npm
DOT ?= dot
BIN ?= ./target/release/transit-reflex
RUN_DIR ?= ./runs

.PHONY: bootstrap doctor build test demo arena live bench soak check-safe replay acceptance verify docs release clean

bootstrap:
	@echo "Checking required toolchains..."
	@$(CARGO) --version
	@rustc --version
	@node --version
	@$(NPM) --version
	@$(DOT) -V
	@if [ -f web/package.json ]; then cd web && $(NPM) install --no-audit --no-fund; fi

doctor:
	@$(CARGO) run --release -p tr-cli -- doctor

build:
	@if [ -f web/package.json ] && [ -d web/node_modules ]; then cd web && $(NPM) run build; fi
	$(CARGO) build --workspace --release

test:
	$(CARGO) test --workspace
	@if [ -f web/package.json ] && [ -d web/node_modules ]; then cd web && $(NPM) run typecheck; fi

demo: build
	$(BIN) demo --seed 20261206 --chunks 12 --out $(RUN_DIR)/demo

arena: build
	$(BIN) arena --host 127.0.0.1 --port 8787

live: build
	$(BIN) live --host 127.0.0.1 --port 8787 --seed 20261206 --policy survive-collect

bench: build
	$(BIN) bench --chunks 10000 --seed-base 100000 --out $(RUN_DIR)/bench

soak: build
	$(BIN) soak --ticks 10000000 --realtime-secs 60 --seed-base 500000 --out $(RUN_DIR)/soak

check-safe: build
	$(BIN) check-safe --samples 50000 --out $(RUN_DIR)/safety

replay: build
	$(BIN) replay --bundle $(RUN_DIR)/demo/replay_bundle.json

acceptance: build
	$(BIN) acceptance --out $(RUN_DIR)/acceptance

verify: build
	$(BIN) verify --bundle $(RUN_DIR)/acceptance --run-negative-controls

docs:
	@echo "Rendering Graphviz diagrams..."
	@for f in docs/diagrams/*.dot; do \
		if [ -f "$$f" ]; then \
			$(DOT) -Tsvg "$$f" -o "$${f%.dot}.svg"; \
			$(DOT) -Tpng "$$f" -o "$${f%.dot}.png"; \
		fi; \
	done

release: test docs acceptance
	$(MAKE) verify
	@echo "Release verification pipeline completed."

clean:
	$(CARGO) clean
	rm -rf $(RUN_DIR) web/dist
