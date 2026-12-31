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
    cargo test --features h7,ttcan
    cargo test --no-default-features --features g0
    cargo test --no-default-features --features g4,asynchronous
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
    cargo clippy --all-targets --features h7,ttcan -- -D warnings
    cargo clippy --all-targets --no-default-features --features g0 -- -D warnings
    cargo clippy --all-targets --no-default-features --features g4,asynchronous -- -D warnings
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
    cd hil/b129 && cargo build --locked --tests --test bus --test id_sweep_bus --test single_wire --test ttcan_bus
    cd hil/b135 && cargo build --locked --tests --test bus --test id_sweep_bus --test ttcan_bus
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

# Typst with the Audiowide font installed draws them from assets/logo/logo.typ
# Export the logo: SVG and PNG, light and dark
logo: logo-vector logo-png

logo-vector:
    just _logo canzone-light.svg lockup light
    just _logo canzone-dark.svg lockup dark
    just _logo mark-light.svg mark light
    just _logo mark-dark.svg mark dark
    just _logo wordmark-light.svg wordmark light
    just _logo wordmark-dark.svg wordmark dark
    just _logo icon.svg icon dark
    just _logo icon-small.svg icon-small dark

logo-png:
    just _logo png/canzone-light-640.png lockup light 640
    just _logo png/canzone-light-1280.png lockup light 1280
    just _logo png/canzone-dark-640.png lockup dark 640
    just _logo png/canzone-dark-1280.png lockup dark 1280
    just _logo png/mark-light-256.png mark light 256
    just _logo png/mark-light-512.png mark light 512
    just _logo png/mark-dark-256.png mark dark 256
    just _logo png/mark-dark-512.png mark dark 512
    just _logo png/icon-small-16.png icon-small dark 16
    just _logo png/icon-small-32.png icon-small dark 32
    just _logo png/icon-small-48.png icon-small dark 48
    just _logo png/icon-128.png icon dark 128
    just _logo png/icon-256.png icon dark 256
    just _logo png/icon-512.png icon dark 512
    just _logo png/social.png social dark

# One variant: the output's extension picks the format, size is the longer side in pixels (empty: natural size)
_logo out kind theme size="":
    typst compile --ppi 72 --input kind={{kind}} --input theme={{theme}} --input size={{size}} assets/logo/render.typ assets/logo/{{out}}
