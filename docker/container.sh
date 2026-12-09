#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ENV_FILE="${SCRIPT_DIR}/.env"

if [ ! -f "${ENV_FILE}" ]; then
	    echo "Error: ${ENV_FILE} が見つかりません。" >&2
	        exit 1
fi

# .env を読み込み
set -a
# shellcheck source=/dev/null
source "${ENV_FILE}"
set +a

FULL_IMAGE="${IMAGE_NAME}:${IMAGE_TAG}"
VOL_PREFIX="${CACHE_VOLUME_PREFIX:-topoarm_isaac}"

usage() {
	    cat <<EOF
Usage: $(basename "$0") <command>

Commands:
  build   Dockerイメージをビルドする (${FULL_IMAGE})
  start   コンテナを起動する (${CONTAINER_NAME})
  enter   起動中のコンテナに bash で入る
  stop    コンテナを停止する
  rm      コンテナを削除する (--volumes でキャッシュボリュームも削除)
  rmi     Dockerイメージを削除する (${FULL_IMAGE})
  status  コンテナとイメージの状態を表示する
EOF
}

cmd_build() {
	    echo "[build] Building ${FULL_IMAGE} (Base: ${ISAAC_LAB_BASE_IMAGE}, ROS 2: ${ROS_DISTRO})..."
	        docker build \
			        -f "${SCRIPT_DIR}/Dockerfile" \
				        -t "${FULL_IMAGE}" \
					        --build-arg "ISAAC_LAB_BASE_IMAGE=${ISAAC_LAB_BASE_IMAGE}" \
						        --build-arg "ROS_DISTRO=${ROS_DISTRO}" \
							        "${SCRIPT_DIR}"
							}

cmd_start() {
    # X11 GUI 表示用の許可（DISPLAY が設定されている場合のみ）
        if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
		        xhost +local:docker >/dev/null 2>&1 || true
			    fi

			        # すでに起動中ならスキップ
				    if docker ps --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
					            echo "[start] コンテナ '${CONTAINER_NAME}' はすでに起動中です。"
						            return 0
							        fi

								    # 停止状態の既存コンテナがあれば再開
								        if docker ps -a --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
										        echo "[start] 既存のコンテナ '${CONTAINER_NAME}' を再開します..."
											        docker start "${CONTAINER_NAME}"
												        return 0
    fi

    echo "[start] 新規コンテナ '${CONTAINER_NAME}' を起動します..."
    docker run -d \
        --name "${CONTAINER_NAME}" \
        --gpus all \
        --network host \
        --ipc host \
        --privileged \
        -e "ACCEPT_EULA=${ACCEPT_EULA}" \
        -e "PRIVACY_CONSENT=${PRIVACY_CONSENT}" \
        -e "DISPLAY=${DISPLAY:-}" \
        -e "NVIDIA_VISIBLE_DEVICES=all" \
        -e "NVIDIA_DRIVER_CAPABILITIES=all" \
        -e "OMNI_KIT_ALLOW_ROOT=1" \
        -e "ROS_DISTRO=${ROS_DISTRO}" \
        -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}" \
        -e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}" \
        -e "ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE}" \
        -v "${REPO_ROOT}:/workspace/ToPoDualArm_Isaac" \
        -v "/tmp/.X11-unix:/tmp/.X11-unix:rw" \
	        -v "${VOL_PREFIX}_cache_kit:/isaac-sim/kit/cache:rw" \
		        -v "${VOL_PREFIX}_cache_ov:/root/.cache/ov:rw" \
			        -v "${VOL_PREFIX}_cache_pip:/root/.cache/pip:rw" \
				        -v "${VOL_PREFIX}_cache_gl:/root/.cache/nvidia/GLCache:rw" \
					        -v "${VOL_PREFIX}_cache_compute:/root/.nv/ComputeCache:rw" \
						        -v "${VOL_PREFIX}_logs:/root/.nvidia-omniverse/logs:rw" \
							        -v "${VOL_PREFIX}_data:/root/.local/share/ov/data:rw" \
								        -v "${VOL_PREFIX}_documents:/root/Documents:rw" \
									        "${FULL_IMAGE}"
									}

cmd_enter() {
    if ! docker ps --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
        echo "[enter] コンテナ '${CONTAINER_NAME}' が起動していません。先に './container.sh start' を実行してください。" >&2
        exit 1
    fi
    docker exec -it "${CONTAINER_NAME}" bash
}

cmd_stop() {
    if docker ps --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
        echo "[stop] コンテナ '${CONTAINER_NAME}' を停止します..."
        docker stop "${CONTAINER_NAME}"
    else
        echo "[stop] コンテナ '${CONTAINER_NAME}' は起動していません。"
    fi
}

cmd_rm() {
    local remove_volumes="${1:-}"
    if docker ps -a --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
        echo "[rm] コンテナ '${CONTAINER_NAME}' を削除します..."
        docker rm -f "${CONTAINER_NAME}"
    else
        echo "[rm] コンテナ '${CONTAINER_NAME}' は存在しません。"
    fi

    if [ "${remove_volumes}" = "--volumes" ]; then
        echo "[rm] キャッシュボリューム (${VOL_PREFIX}_*) を削除します..."
        docker volume rm \
            "${VOL_PREFIX}_cache_kit" \
            "${VOL_PREFIX}_cache_ov" \
            "${VOL_PREFIX}_cache_pip" \
            "${VOL_PREFIX}_cache_gl" \
            "${VOL_PREFIX}_cache_compute" \
            "${VOL_PREFIX}_logs" \
            "${VOL_PREFIX}_data" \
            "${VOL_PREFIX}_documents" 2>/dev/null || true
    fi
}

cmd_rmi() {
    if docker image inspect "${FULL_IMAGE}" >/dev/null 2>&1; then
        echo "[rmi] イメージ '${FULL_IMAGE}' を削除します..."
	        docker rmi "${FULL_IMAGE}"
		    else
			            echo "[rmi] イメージ '${FULL_IMAGE}' は存在しません。"
				        fi
				}

				cmd_status() {
					    echo "=== Image (${FULL_IMAGE}) ==="
					        docker images "${IMAGE_NAME}"
						    echo ""
    echo "=== Container (${CONTAINER_NAME}) ==="
    docker ps -a --filter "name=^/${CONTAINER_NAME}$"
}

case "${1:-help}" in
    build)  cmd_build ;;
    start)  cmd_start ;;
    enter)  cmd_enter ;;
    stop)   cmd_stop ;;
    rm)     cmd_rm "${2:-}" ;;
    rmi)    cmd_rmi ;;
    status) cmd_status ;;
    *)      usage; exit 1 ;;
esac

