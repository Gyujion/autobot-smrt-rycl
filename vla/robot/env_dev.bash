# develop 스택 환경 (옛 ~/waffle_mpx 위에 ~/autobot_ws를 얹음: coin_d4_driver가 옛 워크스페이스에 있음)
# 사용: source ~/env_dev.bash
source ~/waffle_mpx/src/tools/lyrical_env.bash
source ~/autobot_ws/install/local_setup.bash
export ROS_DOMAIN_ID=24 FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
