# OpenVDB is found through its Find module (Ubuntu's libopenvdb-dev ships no
# config package): make it available to vdb_ros' dependents.
find_package(TBB CONFIG REQUIRED)
list(APPEND CMAKE_MODULE_PATH "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/cmake/OpenVDB")
find_package(OpenVDB MODULE REQUIRED)
