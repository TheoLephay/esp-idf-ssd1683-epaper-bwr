# No REQUIRES: main then depends on every component, so the example builds
# whatever the name of the folder the repository was cloned into.
idf_component_register(SRCS "bwr_demo.c")
