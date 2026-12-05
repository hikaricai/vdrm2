#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export PATH="$PWD/../toolchain/install/bin:$PATH"
mkdir -p build-open/state
export XDG_STATE_HOME="$PWD/build-open/state"

iverilog -g2012 -s main_tb -o build-open/main_tb sim/main_tb.sv rtl/main.sv
vvp build-open/main_tb | tee build-open/simulation.log
yosys -Q -T -l build-open/synthesis.log \
    -p 'read_verilog -sv rtl/main.sv; synth_lattice -family xo2 -top led -json build-open/led.json; check -assert; write_verilog -noattr build-open/led-synth.v'
nextpnr-machxo2 --device LCMXO2-2000HC-4TG100C \
    --json build-open/led.json --lpf board.lpf --freq "${FREQ_MHZ:-16.25}" \
    --textcfg build-open/led.config \
    --write build-open/led-routed.json --log build-open/nextpnr.log
ecppack --compress build-open/led.config build-open/led.bit

printf '\nBitstream: %s/build-open/led.bit\n' "$PWD"
