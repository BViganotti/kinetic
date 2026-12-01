SHELL := /bin/sh
CARGO ?= cargo

.PHONY: all build release test acceptance e2e fuzz bench studio fmt check clean coverage policy

all: test

build:
	$(CARGO) build --workspace

release:
	$(CARGO) build --workspace --release

test:
	$(CARGO) test --workspace

acceptance:
	$(CARGO) test --release -p kinetic --tests -- --nocapture

e2e:
	./scripts/e2e.sh

fuzz:
	$(CARGO) run --release -p kinetic-fuzz

bench:
	$(CARGO) run --release -p kinetic-bench

studio:
	$(CARGO) run --release

fmt:
	$(CARGO) fmt --all

check:
	$(CARGO) check --workspace --all-targets

clean:
	$(CARGO) clean

coverage:
	./scripts/coverage.sh

policy:
	./scripts/check_policy.sh
