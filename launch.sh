#!/bin/bash

config=${1:-"./configs/sentry.yaml"}

cd ~/pnx_autoaim_sp/sentry_decision_RM27
source install/setup.bash
cd ~/pnx_autoaim_sp/auto-aim-new
./build/sentry $config