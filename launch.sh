cd ~/pnx_autoaim_sp/sentry_decision_RM27
source install/setup.bash
cd ~/pnx_autoaim_sp/auto-aim-new
./build/sentry ./configs/sentry.yaml

# ./build/sentry ./configs/sentry.yaml \
#   --foxglove=true \
#   --foxglove-host=0.0.0.0 \
#   --foxglove-port=8765
