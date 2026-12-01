SHELL := /bin/sh
CARGO ?= cargo

.PHONY: all build release test acceptance fuzz bench studio fmt check clean coverage

all: test

build:
	$(CARGO) build --workspace

release:
	$(CARGO) build --workspace --release

test:
	$(CARGO) test --workspace

acceptance:
	$(CARGO) test --workspace --test acceptance --release -- --nocapture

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
