#!/bin/bash

set -u

PROJECT_DIR="/home/robot/share/DetectModelCollectSampleProject"
SESSION_NAME="ai_debug"
SOCKET_NAME="ai_debug"
START_SCRIPT="${PROJECT_DIR}/start_ai_debug.sh"
TMUX="/usr/bin/tmux"

cd "${PROJECT_DIR}" || exit 1

echo "========================================"
echo "AI Debug Launcher Started"
echo "Project: ${PROJECT_DIR}"
echo "Session: ${SESSION_NAME}"
echo "Socket: ${SOCKET_NAME}"
echo "========================================"

while true; do

    # 只检查 ai_debug 自己的 tmux Server
    if "${TMUX}" -L "${SOCKET_NAME}" has-session \
        -t "${SESSION_NAME}" 2>/dev/null; then

        echo "$(date '+%Y-%m-%d %H:%M:%S') - ai_debug session is running."

    else

        echo "$(date '+%Y-%m-%d %H:%M:%S') - ai_debug session not found."
        echo "$(date '+%Y-%m-%d %H:%M:%S') - Creating ai_debug session..."

        "${TMUX}" -L "${SOCKET_NAME}" new-session \
            -d \
            -s "${SESSION_NAME}" \
            /bin/bash "${START_SCRIPT}"

        if [ $? -eq 0 ]; then
            echo "$(date '+%Y-%m-%d %H:%M:%S') - ai_debug session created successfully."
        else
            echo "$(date '+%Y-%m-%d %H:%M:%S') - Failed to create ai_debug session."
        fi

    fi

    sleep 5

done
