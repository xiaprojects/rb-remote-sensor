# Simulated sensors, for the BENCH templates. BuildMachine.sh fails if any of it
# reaches another image.
idf_component_register(SRCS "src/rs_sim.c" "src/rs_sim_tc.c" "src/rs_sim_flight.c" INCLUDE_DIRS "include" REQUIRES rs_core)
