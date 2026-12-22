# canzone: no_std driver for the Bosch M_CAN / ST FDCAN peripheral.

# `just jobs=N <recipe>` caps build and test parallelism for that run; unset leaves CARGO_BUILD_JOBS and
# NEXTEST_TEST_THREADS as inherited.
jobs := ""
export CARGO_BUILD_JOBS := if jobs != "" { jobs } else { env_var_or_default('CARGO_BUILD_JOBS', num_cpus()) }
export NEXTEST_TEST_THREADS := if jobs != "" { jobs } else { env_var_or_default('NEXTEST_TEST_THREADS', 'num-cpus') }

# Bare `just` only lists the recipes
default:
    @just --list

# `--changed` runs only the crates changed against main and those depending on them, through changedtests
# The tests: all of them (test-all), or with --changed only what changed
test *flags:
    {{ if flags == "--changed" { "changedtests run" } else { just_executable() + " test-all " + flags } }}

# Host tests of each chip, then the generated registers against their generator
test-all:
    cargo test --features h7
    cargo test --features g0
    cargo test --features g4
    cargo test --features h7,stats
    cargo test --features g0,stats
    cargo test --features h7,asynchronous
    cargo test --features g0,asynchronous
    cargo test --manifest-path hil/common/Cargo.toml
    cargo test --manifest-path hil/host/Cargo.toml
    cargo run --manifest-path tools/gen-pac/Cargo.toml -- --check

# The G0 library alone does not build for thumbv6m yet (FEATURES.md P2); `just mcu` builds it there as the B129
# firmware uses it.
# Format check and clippy without warnings, host, H7 and G4
lint:
    cargo fmt --all --check
    cargo clippy --all-targets --features h7,asynchronous -- -D warnings
    cargo clippy --all-targets --features g0 -- -D warnings
    cargo clippy --all-targets --features g4 -- -D warnings
    cargo clippy --all-targets --features h7,stats -- -D warnings
    cargo clippy --target thumbv7em-none-eabihf --features h7,embassy -- -D warnings
    cargo clippy --target thumbv7em-none-eabihf --features h7,embassy,stats -- -D warnings
    cargo clippy --target thumbv7em-none-eabihf --no-default-features --features h7 -- -D warnings
    cargo clippy --target thumbv7em-none-eabihf --features g4,embassy -- -D warnings
    cargo clippy --target thumbv7em-none-eabihf --no-default-features --features g4 -- -D warnings
    cargo clippy --manifest-path hil/common/Cargo.toml --all-targets -- -D warnings
    cargo clippy --manifest-path hil/host/Cargo.toml --all-targets -- -D warnings

# `--tests` leaves out the tests that need a second node or jumpers, so they are named.
# Build the firmware crates: the HIL tests of each board and the examples (no board needed)
mcu:
    cd hil/b129 && cargo build --locked --tests --test bus --test id_sweep_bus --test single_wire
    cd hil/b135 && cargo build --locked --tests --test bus --test id_sweep_bus
    cd examples/h7_embassy && cargo build --locked
    cd examples/g0_embassy && cargo build --locked
    cd examples/g0_embassy && cargo build --locked --no-default-features --features b129a

# A library: nothing to put on PATH, install is a build check
install:
    cargo build --release --target thumbv7em-none-eabihf --features h7,embassy

# Bring this checkout up to main: refuses on local changes, then pull and install
deploy:
    test -z "$(git status --porcelain)" || { echo "local changes, refusing to deploy"; git status --short; exit 1; }
    git pull --ff-only
    just install
