# Pure C: no ESP-IDF or FreeRTOS header (test/host checks it)
file(GLOB srcs "src/*.c")
idf_component_register(SRCS ${srcs} INCLUDE_DIRS "include")
# The template chooses the drivers and the ranges: rs_config.h has the defaults
if(RS_TEMPLATE)
  target_compile_options(${COMPONENT_LIB} PRIVATE
    "SHELL:-include \"${CMAKE_CURRENT_LIST_DIR}/../../main/BuildMachine-Template-${RS_TEMPLATE}.h\"")
endif()
