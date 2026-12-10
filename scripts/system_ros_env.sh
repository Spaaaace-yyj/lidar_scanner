#!/usr/bin/env bash
# Source this only inside the scanner's build/start subprocess. The calling
# terminal keeps its Conda environment, ROS settings and other workspaces.
scanner_prepare_system_environment() {
  local scanner_name scanner_prefix scanner_entry scanner_keep scanner_skip
  local -a scanner_prefixes=() scanner_entries=()
  for scanner_name in ${!CONDA_PREFIX@} VIRTUAL_ENV; do
    scanner_prefix="${!scanner_name:-}"
    [[ -n "$scanner_prefix" ]] && scanner_prefixes+=("${scanner_prefix%/}")
  done
  # Keep GPU/system library paths, remove active Conda/venv library directories.
  scanner_keep=""
  IFS=: read -r -a scanner_entries <<< "${LD_LIBRARY_PATH:-}"
  for scanner_entry in "${scanner_entries[@]}"; do
    [[ -z "$scanner_entry" ]] && continue
    scanner_skip=false
    for scanner_prefix in "${scanner_prefixes[@]}"; do
      if [[ "$scanner_entry" == "$scanner_prefix" || "$scanner_entry" == "$scanner_prefix/"* ]]; then
        scanner_skip=true
      fi
    done
    if [[ "$scanner_skip" == false ]]; then
      scanner_keep+="${scanner_keep:+:}$scanner_entry"
    fi
  done
  export LD_LIBRARY_PATH="$scanner_keep"
  export PATH="/usr/bin:/bin:$PATH"
  export PYTHONNOUSERSITE=1
  unset PYTHONHOME PYTHONPATH CONDA_PREFIX VIRTUAL_ENV
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH
  unset CMAKE_INCLUDE_PATH CMAKE_LIBRARY_PATH
}
