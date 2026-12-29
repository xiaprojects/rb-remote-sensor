idf_component_register(SRCS "app_main.c" "app_ems.c" "app_knob.c" "app_sim.c" INCLUDE_DIRS "." 
  PRIV_REQUIRES rs_core rs_platform rs_sim esp_timer esp_hw_support esp_system log)

# The template becomes BuildMachine.h in the build directory: no tracked file changes
set(rs_template "${CMAKE_CURRENT_SOURCE_DIR}/BuildMachine-Template-${RS_TEMPLATE}.h")
if(NOT RS_TEMPLATE OR NOT EXISTS "${rs_template}")
  message(FATAL_ERROR "Pass -DRS_TEMPLATE=<name>, one of main/BuildMachine-Template-<name>.h (got '${RS_TEMPLATE}')")
endif()
if(NOT RS_VERSION)
  set(RS_VERSION "dev")
endif()
configure_file("${rs_template}" "${CMAKE_CURRENT_BINARY_DIR}/config/BuildMachine.h" COPYONLY)
target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/config")
target_compile_definitions(${COMPONENT_LIB} PRIVATE
  "RS_VERSION=\"${RS_VERSION}\"" "RS_TEMPLATE_NAME=\"${RS_TEMPLATE}\"")
