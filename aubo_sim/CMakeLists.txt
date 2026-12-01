cmake_minimum_required(VERSION 3.16)
project(aubo_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  meshes
  config
  world
  launch
  rviz
  models
  data
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/base_compensator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME base_compensator
)

install(PROGRAMS scripts/base_predictor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME base_predictor
)

install(PROGRAMS scripts/wave_base.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME wave_base
)

install(PROGRAMS scripts/base_state_estimator.py
  DESTINATION lib/${PROJECT_NAME} RENAME base_state_estimator)
install(FILES scripts/motion_models.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/mpc_controller.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/residual_predictor.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/train_residual.py
  DESTINATION lib/${PROJECT_NAME} RENAME train_residual)
install(FILES README-运动补偿.md DESTINATION share/${PROJECT_NAME})
install(FILES README-神经网络残差.md DESTINATION share/${PROJECT_NAME})
install(FILES README-MPC.md requirements-mpc.txt DESTINATION share/${PROJECT_NAME})
ament_package()
