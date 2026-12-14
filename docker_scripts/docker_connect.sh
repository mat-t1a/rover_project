#!/bin/bash

# Default container name for the rover simulation
CNT_NAME="${1:-rover_project_cnt}"

# Connect to the running container with an interactive bash shell
docker exec -it "$CNT_NAME" bash
