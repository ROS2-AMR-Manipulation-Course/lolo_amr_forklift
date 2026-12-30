cmake_minimum_required(VERSION 3.8)
project(lolo_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/cloud_frame_relay.py scripts/open_gui_when_ready.py
  DESTINATION lib/${PROJECT_NAME}
)

# Only the models used by the LOLO worlds are installed. Other folders in
# models/ (further Jetty demo models) stay in the source tree.
set(LOLO_MODELS
  # LOLO models (tools/generate_warehouse.py)
  cardboard_box loading_dock pallet_empty pallet_loaded pallet_rack
  pallet_stack safety_barrier warehouse_column warehouse_obstacle
  # Movable test pallets (Step 06B)
  pallet_dynamic_empty pallet_dynamic_loaded pallet_dynamic_offset_100
  pallet_dynamic_offset_150 pallet_dynamic_overload
  # Movable test pallets with ArUco markers (tools/generate_marker_pallets.py)
  pallet_aruco_0 pallet_aruco_1 pallet_aruco_2 pallet_aruco_3 pallet_aruco_4
  pallet_aruco_5 pallet_aruco_6 pallet_aruco_7 pallet_aruco_8
  # Static rack pallets of lolo_warehouse_v2.sdf, ids 10 to 23
  pallet_aruco_10 pallet_aruco_11 pallet_aruco_12 pallet_aruco_13 pallet_aruco_14
  pallet_aruco_15 pallet_aruco_16 pallet_aruco_17 pallet_aruco_18 pallet_aruco_19
  pallet_aruco_20 pallet_aruco_21 pallet_aruco_22 pallet_aruco_23
  # Charging station at home (tools/generate_marker_pallets.py)
  charging_station_aruco_9
  # Third party, see ATTRIBUTION.md in each folder
  55gal_Drum Cable_Spool Hand_Cart Ladder Packing_Station Pallet_Jack
)
foreach(model ${LOLO_MODELS})
  install(DIRECTORY models/${model} DESTINATION share/${PROJECT_NAME}/models)
endforeach()

ament_package()
