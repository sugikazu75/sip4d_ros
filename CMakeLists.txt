cmake_minimum_required(VERSION 3.0.2)
project(sip4d_ros)

find_package(catkin REQUIRED)

# src/sip4d_ros を Python パッケージとして公開する
catkin_python_setup()

catkin_package()

# Install scripts
catkin_install_python(PROGRAMS
  scripts/sip4d_collect.py
  scripts/sip4d_pack.py
  scripts/sip4d_unpack.py
  scripts/sip4d_validate.py
  scripts/sip4d_upload.py
  scripts/bag2sip4d_converter.py
  scripts/sip4d_https_upload.py
  scripts/make_zip.py
  scripts/imu_data_collection.py
  scripts/imu_data_embed.py
  scripts/upload_imu_data.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
