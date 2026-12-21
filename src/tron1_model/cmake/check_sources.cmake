# Is the thunder model (generated/) made from the current sources? Compares the SHA-256 of tron1_description's
# urdf/tron1.urdf and of config/tron1.yaml with those recorded in generated/SOURCES by the generation.
#   cmake -DURDF=<file> -DYAML=<file> -DSOURCES=<file> [-DSTRICT=ON] -P check_sources.cmake
# Every build runs it as a warning, so that the workspace builds without thunder; the test (STRICT) fails.
file(SHA256 "${URDF}" urdf_sha)
file(SHA256 "${YAML}" yaml_sha)
file(STRINGS "${SOURCES}" recorded REGEX "^[0-9a-f]+  ")
if(NOT recorded STREQUAL "${urdf_sha}  tron1.urdf;${yaml_sha}  tron1.yaml")
  set(text "the thunder model (tron1_model/generated) is stale: tron1_description/urdf/tron1.urdf or "
           "tron1_model/config/tron1.yaml changed after it was generated. Regenerate it (generate_models.bash, "
           "thunder step, see tron1_model/README.md).")
  if(STRICT)
    message(FATAL_ERROR ${text})
  endif()
  message(WARNING ${text})
endif()
