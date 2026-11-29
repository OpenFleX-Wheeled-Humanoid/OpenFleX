#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HOME_OPENFLEX_ROOT="${HOME}/openflex_all"
HOME_WORKSPACE_DIR="${HOME_OPENFLEX_ROOT}/openflex_ws"
if [[ -n "${OPENFLEX_WORKSPACE:-}" ]]; then
  WORKSPACE_DIR="$(cd "${OPENFLEX_WORKSPACE}" && pwd)"
elif [[ -d "${SCRIPT_DIR}/src" ]]; then
  WORKSPACE_DIR="${SCRIPT_DIR}"
elif [[ "$(basename "$(dirname "${SCRIPT_DIR}")")" == "src" ]]; then
  WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
elif [[ -d "${SCRIPT_DIR}/../src" ]]; then
  WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
elif [[ -d "${HOME_WORKSPACE_DIR}/src" ]]; then
  WORKSPACE_DIR="${HOME_WORKSPACE_DIR}"
else
  WORKSPACE_DIR="${SCRIPT_DIR}"
fi
OPENFLEX_ROOT="$(cd "${WORKSPACE_DIR}/.." && pwd)"
DRIVER_DIR="${OPENFLEX_ROOT}/openflex_drivers"
DRIVER_PLATFORM_DIR="22.04-amd64-humble"
PLATFORM=""
PLATFORM_OPTION_SET=0
PLATFORM_LABEL="Ubuntu 22.04 amd64 / ROS 2 Humble"
PLATFORM_OS_VERSION="22.04"
PLATFORM_ARCH="amd64"
ROS_DISTRO="humble"
OPENFLEX_GIT_ORG="${OPENFLEX_GIT_ORG:-https://github.com/OpenFleX-Wheeled-Humanoid}"
OPENFLEX_GIT_BRANCH="${OPENFLEX_GIT_BRANCH:-v1.0_basic}"
if [[ -n "${OPENFLEX_INSTALL_ROOT:-}" ]]; then
  BOOTSTRAP_ROOT="$(mkdir -p "${OPENFLEX_INSTALL_ROOT}" && cd "${OPENFLEX_INSTALL_ROOT}" && pwd)"
elif [[ -n "${OPENFLEX_WORKSPACE:-}" ]]; then
  BOOTSTRAP_ROOT="$(cd "${WORKSPACE_DIR}/.." && pwd)"
else
  BOOTSTRAP_ROOT="${HOME_OPENFLEX_ROOT}"
fi
ROS_SETUP="/opt/ros/humble/setup.bash"
BUILD_TYPE="Release"
PARALLEL_WORKERS="2"
PYPI_INDEX_URL="${OPENFLEX_PIP_INDEX_URL:-https://pypi.tuna.tsinghua.edu.cn/simple}"
KCAN_SDK_VERSION="${KCAN_SDK_VERSION:-1.2.2}"
KCAN_DKMS_VERSION="${KCAN_DKMS_VERSION:-8.20.0}"
KCAN_SDK_URL="${KCAN_SDK_URL:-https://gitee.com/ChengDu-KunHong/KH-UCANFD_Linux_SDK/releases/download/v${KCAN_SDK_VERSION}/KH-UCANFD_Linux_SDK.zip}"
KCAN_SDK_ZIP="${KCAN_SDK_ZIP:-${HOME}/KH-UCANFD_Linux_SDK.zip}"
KCAN_SDK_DIR="${KCAN_SDK_DIR:-${HOME}/KH-UCANFD_LinuxSDK-v${KCAN_SDK_VERSION}}"
KCAN_DKMS_NAME="${KCAN_DKMS_NAME:-kcan}"
KCAN_DKMS_SRC="${KCAN_DKMS_SRC:-/usr/src/${KCAN_DKMS_NAME}-${KCAN_DKMS_VERSION}}"
DRY_RUN=0
SKIP_INSTALL=0
SKIP_BUILD=0
SKIP_DESKTOP=0
MODE=""

usage() {
  cat <<'USAGE'
Usage:
  ./install_openflex_drivers_and_build.sh [options]

Options:
  --openflex         Run initial OpenFlex installation and build.
  --desktop          Create the OpenFlex desktop GUI launcher only.
  --vr               Install OpenFlex VR Android software only.
  --camera           Configure camera serial numbers, write them into packages, rebuild.
  --lidar            Configure MID360 network settings, write them into packages, rebuild.
  --env              Install OpenFlex runtime/build environment only.
  --environment      Install OpenFlex runtime/build environment only.
  --compile          Build all discovered ROS packages; detect the host platform.
  --kcan             Install KCAN Linux driver only.
  --sync-source      Check per-component metadata and download/update sources only.
  --dry-run          Print install/build steps without executing them.
  --skip-install     Do not install deb packages from the selected platform directory.
  --skip-build       Do not build workspace packages.
  --skip-desktop     Do not create the OpenFlex desktop launcher.
  --jobs N           Pass --parallel-workers N to colcon. Default: 2.
  --platform TARGET  Select humble or jazzy for environment or initial installation.
  -h, --help         Show this help.

The source sync mode reads openflex_component.yaml from each managed repository,
compares its revision with the same Branch on GitHub, and asks before downloading
or updating a component. Local .git metadata is not required.

Select the host platform before choosing or running an installation mode.
The script installs only packages from the matching directory:
  ../openflex_drivers/22.04-amd64-humble/
  ../openflex_drivers/24.04-arm64-Jazzy-Jetson/

Builds discover ROS packages under the current workspace's src directory and
compile them together with colcon in dependency order. Missing optional modules
and packages marked COLCON_IGNORE are omitted automatically.
Camera/lidar configuration saves ~/.openflex YAMLs (read directly by
navigation), overwrites the SN/IP values in each other package's own parameter
files under src/, then rebuilds the whole workspace so install/ holds the new
values. Restart the relevant launch after the build.

VR software install:
  Installs adb, then installs the selected Pico or Quest APK from:
  ../openflex_vr_apk/apk/
USAGE
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --openflex)
      MODE="openflex"
      shift
      ;;
    --desktop)
      MODE="desktop"
      shift
      ;;
    --vr)
      MODE="vr"
      shift
      ;;
    --camera)
      MODE="camera"
      shift
      ;;
    --lidar)
      MODE="lidar"
      shift
      ;;
    --env|--environment)
      MODE="environment"
      shift
      ;;
    --compile)
      MODE="compile"
      shift
      ;;
    --kcan)
      MODE="kcan"
      shift
      ;;
    --sync-source)
      MODE="sync-source"
      shift
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --skip-install)
      SKIP_INSTALL=1
      shift
      ;;
    --skip-build)
      SKIP_BUILD=1
      shift
      ;;
    --skip-desktop)
      SKIP_DESKTOP=1
      shift
      ;;
    --jobs)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --jobs requires a value" >&2
        exit 2
      fi
      PARALLEL_WORKERS="$2"
      shift 2
      ;;
    --platform)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --platform requires humble or jazzy" >&2
        exit 2
      fi
      PLATFORM="$2"
      PLATFORM_OPTION_SET=1
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

run() {
  echo "+ $*"
  if [[ "${DRY_RUN}" -eq 0 ]]; then
    "$@"
  fi
}

require_not_root() {
  if [[ "${EUID}" -eq 0 ]]; then
    echo "ERROR: do not run this script with sudo." >&2
    echo "       The script will ask for sudo only when installing deb dependencies." >&2
    echo "       ROS/colcon packages must be built as the normal user." >&2
    exit 1
  fi
}

request_sudo_for_install() {
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo -v"
    return
  fi

  echo "System deb installation requires sudo. Please enter your password if prompted."
  sudo -v
}

ensure_git_available() {
  if command -v git >/dev/null 2>&1; then
    return
  fi

  echo "git is required to download OpenFlex source repositories."
  request_sudo_for_install

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo apt update -y"
    echo "+ sudo apt-get install -y git"
    return
  fi

  run sudo apt update -y
  run sudo apt-get install -y git
}

source_if_exists() {
  local setup_file="$1"
  if [[ -f "${setup_file}" ]]; then
    set +u
    # shellcheck source=/dev/null
    source "${setup_file}"
    set -u
  fi
}

source_required() {
  local setup_file="$1"
  require_file "${setup_file}"
  set +u
  # shellcheck source=/dev/null
  source "${setup_file}"
  set -u
}

require_sync_tools() {
  local command_name
  for command_name in curl unzip; do
    if ! command -v "${command_name}" >/dev/null 2>&1; then
      echo "ERROR: ${command_name} is required for source download/update." >&2
      exit 1
    fi
  done
}

manifest_value() {
  local manifest="$1"
  local key="$2"
  awk -F: -v wanted="${key}" '$1 ~ "^[[:space:]]*" wanted "[[:space:]]*$" {sub(/^[[:space:]]*/, "", $2); sub(/[[:space:]]*$/, "", $2); print $2; exit}' "${manifest}"
}

manifest_required_files() {
  local manifest="$1"
  awk '
    /^required_files:[[:space:]]*$/ { in_list=1; next }
    in_list && /^  -[[:space:]]+/ { sub(/^  -[[:space:]]+/, ""); print; next }
    in_list && !/^[[:space:]]*$/ { exit }
  ' "${manifest}"
}

revision_is_newer() {
  local local_revision="$1"
  local remote_revision="$2"
  [[ "${local_revision}" != "${remote_revision}" && "$(printf '%s\n%s\n' "${local_revision}" "${remote_revision}" | sort -V | tail -n1)" == "${remote_revision}" ]]
}

component_is_complete() {
  local target_path="$1"
  local component_name="$2"
  local expected_branch="$3"
  local manifest="${target_path}/openflex_component.yaml"
  local required_file

  [[ -d "${target_path}" && -f "${manifest}" ]] || return 1
  [[ "$(manifest_value "${manifest}" name)" == "${component_name}" ]] || return 1
  [[ "$(manifest_value "${manifest}" branch)" == "${expected_branch}" ]] || return 1

  while IFS= read -r required_file; do
    [[ -z "${required_file}" ]] && continue
    [[ -e "${target_path}/${required_file}" ]] || return 1
  done < <(manifest_required_files "${manifest}")
}

confirm_sync_action() {
  local prompt="$1"
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "  ${prompt} [dry-run: no]"
    return 1
  fi
  local answer
  while true; do
    if [[ -r /dev/tty ]]; then
      read -r -p "  ${prompt} [yes/no]: " answer </dev/tty || return 1
    elif [[ -t 0 ]]; then
      read -r -p "  ${prompt} [yes/no]: " answer || return 1
    else
      echo "  ${prompt} [non-interactive: no]"
      return 1
    fi
    case "${answer,,}" in
      yes)
        return 0
        ;;
      no|"")
        return 1
        ;;
      *)
        echo "  请输入 yes 或 no。" >&2
        ;;
    esac
  done
}

require_file() {
  local path="$1"
  if [[ ! -f "${path}" ]]; then
    echo "ERROR: missing required file: ${path}" >&2
    exit 1
  fi
}

require_dir() {
  local path="$1"
  if [[ ! -d "${path}" ]]; then
    echo "ERROR: missing required directory: ${path}" >&2
    exit 1
  fi
}

trim_whitespace() {
  local value="$1"
  value="$(printf '%s' "${value}" | sed 's/^[[:space:]]*//; s/[[:space:]]*$//')"
  printf '%s' "${value}"
}

first_existing_file() {
  local candidate
  for candidate in "$@"; do
    if [[ -f "${candidate}" ]]; then
      printf '%s\n' "${candidate}"
      return 0
    fi
  done
  return 1
}

# swerve_base_panel is already tracked inside system_bringup_layer. Cloning it
# separately would conflict with the non-empty directory on a fresh install.
openflex_repo_specs() {
  cat <<'EOF'
openflex_drivers|openflex_drivers
openflex_vr_apk|openflex_vr_apk
OpenFleX|openflex_ws/src/OpenFleX
openflex_EXO|openflex_ws/src/openflex_EXO
openflex_mujoco|openflex_ws/src/openflex_mujoco
openflex_vr_bridge|openflex_ws/src/openflex_vr_bridge
openflex_vla|openflex_ws/src/openflex_vla
openarmx_description|openflex_ws/src/openflex_armx/openarmx_description
openarmx_ros2|openflex_ws/src/openflex_armx/openarmx_ros2
openarmx_teleop_vr|openflex_ws/src/openflex_armx/openarmx_teleop_vr
openarmx_tools|openflex_ws/src/openflex_armx/openarmx_tools
openarmx_hands|openflex_ws/src/openflex_armx/openarmx_hands
base_model_interface_layer|openflex_ws/src/openflex_chassis/base_model_interface_layer
hardware_sensor_layer|openflex_ws/src/openflex_chassis/hardware_sensor_layer
mapping_localization_layer|openflex_ws/src/openflex_chassis/mapping_localization_layer
motion_control_layer|openflex_ws/src/openflex_chassis/motion_control_layer
navigation_layer|openflex_ws/src/openflex_chassis/navigation_layer
openflex_rtabmap|openflex_ws/src/openflex_chassis/openflex_rtabmap
system_bringup_layer|openflex_ws/src/openflex_chassis/system_bringup_layer
tools_common_layer|openflex_ws/src/openflex_chassis/tools_common_layer
openarmx_head_bringup|openflex_ws/src/openflex_head/openarmx_head_bringup
openarmx_head_description|openflex_ws/src/openflex_head/openarmx_head_description
openarmx_head_hardware|openflex_ws/src/openflex_head/openarmx_head_hardware
openarmx_head_teleop_vr_pico|openflex_ws/src/openflex_head/openarmx_head_teleop_vr_pico
openarmx_head_tools|openflex_ws/src/openflex_head/openarmx_head_tools
openarmx_head_visio_h264|openflex_ws/src/openflex_head/openarmx_head_visio_h264
openarmx_integrated_bringup|openflex_ws/src/openflex_integrated/openarmx_integrated_bringup
openarmx_integrated_description|openflex_ws/src/openflex_integrated/openarmx_integrated_description
openflex_gui|openflex_ws/src/openflex_integrated/openflex_gui
openflex_manager|openflex_ws/src/openflex_integrated/openflex_manager
lift_slide_bringup|openflex_ws/src/openflex_lift_slide/lift_slide_bringup
lift_slide_description|openflex_ws/src/openflex_lift_slide/lift_slide_description
lift_slide_driver|openflex_ws/src/openflex_lift_slide/lift_slide_driver
lift_slide_msgs|openflex_ws/src/openflex_lift_slide/lift_slide_msgs
lift_slide_panel|openflex_ws/src/openflex_lift_slide/lift_slide_panel
EOF
}

refresh_workspace_paths() {
  WORKSPACE_DIR="${BOOTSTRAP_ROOT}/openflex_ws"
  OPENFLEX_ROOT="${BOOTSTRAP_ROOT}"
  DRIVER_DIR="${OPENFLEX_ROOT}/openflex_drivers"
  if [[ -n "${DRIVER_PLATFORM_DIR}" ]]; then
    DRIVER_DIR="${DRIVER_DIR}/${DRIVER_PLATFORM_DIR}"
  fi
}

select_platform() {
  if [[ -z "${PLATFORM}" ]]; then
    if [[ ! -r /dev/tty ]]; then
      echo "错误：非交互模式下请使用 --platform humble 或 --platform jazzy 指定平台。" >&2
      exit 2
    fi
    cat <<'MENU'
请选择目标主机平台：
  [1] Ubuntu 22.04 amd64（ROS 2 Humble）
  [2] Ubuntu 24.04 arm64 Jetson（ROS 2 Jazzy）
MENU
    read -r -p "请输入平台编号 [1/2]：" PLATFORM </dev/tty || {
      echo "错误：读取平台选项失败。" >&2
      exit 2
    }
  fi

  case "${PLATFORM,,}" in
    1|humble|22.04_amd|22.04-amd64-humble)
      PLATFORM="humble"
      PLATFORM_LABEL="Ubuntu 22.04 amd64 / ROS 2 Humble"
      PLATFORM_OS_VERSION="22.04"
      PLATFORM_ARCH="amd64"
      PLATFORM_DRIVER_DIR="22.04-amd64-humble"
      ROS_DISTRO="humble"
      ;;
    2|jazzy|24.04_arm_jetson|24.04-arm64-jazzy-jetson)
      PLATFORM="jazzy"
      PLATFORM_LABEL="Ubuntu 24.04 arm64 Jetson / ROS 2 Jazzy"
      PLATFORM_OS_VERSION="24.04"
      PLATFORM_ARCH="arm64"
      PLATFORM_DRIVER_DIR="24.04-arm64-Jazzy-Jetson"
      ROS_DISTRO="jazzy"
      ;;
    *)
      echo "错误：未知平台 '${PLATFORM}'。请输入 humble 或 jazzy。" >&2
      exit 2
      ;;
  esac

  ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
  DRIVER_DIR="${OPENFLEX_ROOT}/openflex_drivers/${PLATFORM_DRIVER_DIR}"
  validate_selected_platform
  echo "已选择主机平台：${PLATFORM_LABEL}"
  echo "  ROS 环境脚本：${ROS_SETUP}"
  echo "  驱动包目录：${DRIVER_DIR}"
}

auto_detect_platform() {
  local os_id="unknown"
  local os_version="unknown"
  local host_arch="unknown"

  if [[ -r /etc/os-release ]]; then
    # shellcheck disable=SC1091
    . /etc/os-release
    os_id="${ID:-unknown}"
    os_version="${VERSION_ID:-unknown}"
  fi
  if command -v dpkg >/dev/null 2>&1; then
    host_arch="$(dpkg --print-architecture)"
  fi

  case "${os_id}:${os_version}:${host_arch}" in
    ubuntu:22.04:amd64)
      PLATFORM="humble"
      ;;
    ubuntu:24.04:arm64)
      PLATFORM="jazzy"
      ;;
    *)
      echo "ERROR: cannot detect a supported OpenFlex platform for ${os_id} ${os_version} ${host_arch}." >&2
      echo "       Supported hosts: Ubuntu 22.04 amd64 (Humble), Ubuntu 24.04 arm64 (Jazzy)." >&2
      exit 1
      ;;
  esac

  select_platform
  if [[ "${DRY_RUN}" -eq 0 && ! -r "${ROS_SETUP}" ]]; then
    echo "ERROR: the detected ROS environment is missing: ${ROS_SETUP}" >&2
    exit 1
  fi
}

validate_selected_platform() {
  local os_id="unknown"
  local os_version="unknown"
  local host_arch="unknown"

  if [[ -r /etc/os-release ]]; then
    # shellcheck disable=SC1091
    . /etc/os-release
    os_id="${ID:-unknown}"
    os_version="${VERSION_ID:-unknown}"
  fi
  if command -v dpkg >/dev/null 2>&1; then
    host_arch="$(dpkg --print-architecture)"
  fi

  if [[ "${os_id}" != "ubuntu" || "${os_version}" != "${PLATFORM_OS_VERSION}" || "${host_arch}" != "${PLATFORM_ARCH}" ]]; then
    if [[ "${DRY_RUN}" -eq 1 ]]; then
      echo "WARNING: dry-run platform ${PLATFORM_LABEL} does not match this host (${os_id} ${os_version} ${host_arch}); no packages will be installed."
      return
    fi
    echo "ERROR: selected ${PLATFORM_LABEL}, but this host is ${os_id} ${os_version} ${host_arch}." >&2
    echo "       Select the matching platform; cross-platform package installation is not supported." >&2
    exit 1
  fi
}

ensure_bootstrap_layout() {
  refresh_workspace_paths
  echo "Preparing OpenFlex workspace layout:"
  echo "  ${OPENFLEX_ROOT}"

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ mkdir -p ${OPENFLEX_ROOT}/openflex_maps ${OPENFLEX_ROOT}/openflex_models ${WORKSPACE_DIR}/src"
    echo "+ mkdir -p ${WORKSPACE_DIR}/src/openflex_armx ${WORKSPACE_DIR}/src/openflex_head ${WORKSPACE_DIR}/src/openflex_integrated ${WORKSPACE_DIR}/src/openflex_lift_slide ${WORKSPACE_DIR}/src/openflex_chassis"
    return
  fi

  mkdir -p \
    "${OPENFLEX_ROOT}/openflex_maps" \
    "${OPENFLEX_ROOT}/openflex_models" \
    "${WORKSPACE_DIR}/src" \
    "${WORKSPACE_DIR}/src/openflex_armx" \
    "${WORKSPACE_DIR}/src/openflex_head" \
    "${WORKSPACE_DIR}/src/openflex_integrated" \
    "${WORKSPACE_DIR}/src/openflex_lift_slide" \
    "${WORKSPACE_DIR}/src/openflex_chassis"
}

install_component_directory() {
  local repo_name="$1"
  local extracted_dir="$2"
  local target_path="$3"
  local backup_root="${OPENFLEX_ROOT}/source_backups/${repo_name}"
  local backup_dir="" backup_path=""

  mkdir -p "$(dirname "${target_path}")" || return 1
  if [[ -e "${target_path}" || -L "${target_path}" ]]; then
    mkdir -p "${backup_root}" || return 1
    backup_dir="$(mktemp -d "${backup_root}/$(date +%Y%m%d-%H%M%S).XXXXXX")" || return 1
    backup_path="${backup_dir}/${repo_name}"
    if ! mv -T -- "${target_path}" "${backup_path}"; then
      rmdir -- "${backup_dir}" || true
      return 1
    fi
    echo "  backed up previous component to ${backup_path}"
  fi

  if mv -T -- "${extracted_dir}" "${target_path}"; then
    return 0
  fi

  echo "ERROR: failed to install ${repo_name} at ${target_path}" >&2
  if [[ -n "${backup_path}" ]]; then
    if [[ ! -e "${target_path}" && ! -L "${target_path}" ]] && mv -T -- "${backup_path}" "${target_path}"; then
      rmdir -- "${backup_dir}" || true
      echo "  restored previous component to ${target_path}"
    else
      echo "  previous component is available at ${backup_path}" >&2
    fi
  fi
  return 1
}

sync_component() {
  local repo_name="$1"
  local relative_path="$2"
  local target_path="${OPENFLEX_ROOT}/${relative_path}"
  local remote_manifest_url="https://raw.githubusercontent.com/${OPENFLEX_GIT_ORG##*/}/${repo_name}/${OPENFLEX_GIT_BRANCH}/openflex_component.yaml"
  local archive_url="https://codeload.github.com/${OPENFLEX_GIT_ORG##*/}/${repo_name}/zip/refs/heads/${OPENFLEX_GIT_BRANCH}"
  local local_manifest="${target_path}/openflex_component.yaml"
  local remote_manifest
  local remote_name
  local remote_branch
  local update_policy="check_and_update"
  local local_revision="0"
  local remote_revision="0"
  local temp_dir archive_file extracted_dir

  echo
  echo "Checking component: ${repo_name}"
  echo "  path:   ${target_path}"
  echo "  branch: ${OPENFLEX_GIT_BRANCH}"

  # These platform-specific binary payloads are managed locally. Treating
  # their parent directory as an incomplete source checkout could replace it
  # with the upstream generic driver repository.
  if [[ "${repo_name}" == "openflex_drivers" ]] && \
    { [[ -d "${target_path}/22.04-amd64-humble" ]] || [[ -d "${target_path}/24.04-arm64-Jazzy-Jetson" ]]; }; then
    echo "  platform driver directory exists; skipping source sync to preserve local packages."
    return 0
  fi

  # VLA is an optional, separately managed component. Its repository does not
  # provide the openflex_component.yaml metadata used by the other components.
  # Treat the directory itself as the installation marker: keep any existing
  # copy untouched, and download the branch archive directly only when absent.
  if [[ "${repo_name}" == "openflex_vla" ]]; then
    if [[ -d "${target_path}" ]]; then
      echo "  local VLA directory exists; skipping remote metadata and update checks."
      return 0
    fi

    echo "  local VLA directory is missing; downloading the branch archive directly."
    if [[ "${DRY_RUN}" -eq 1 ]]; then
      echo "+ curl -fL --retry 2 --connect-timeout 10 -o <temporary>/openflex_vla.zip ${archive_url}"
      echo "+ unzip -q <temporary>/openflex_vla.zip -d <temporary>"
      echo "+ install extracted VLA directory at ${target_path}"
      return 0
    fi

    temp_dir="$(mktemp -d)"
    archive_file="${temp_dir}/${repo_name}.zip"
    if ! curl -fL --retry 2 --connect-timeout 10 -o "${archive_file}" "${archive_url}"; then
      echo "ERROR: failed to download ${repo_name} from ${archive_url}" >&2
      return 1
    fi
    if ! unzip -q "${archive_file}" -d "${temp_dir}"; then
      echo "ERROR: downloaded archive is invalid: ${repo_name}" >&2
      return 1
    fi
    extracted_dir="$(find "${temp_dir}" -mindepth 1 -maxdepth 1 -type d ! -name '.*' -print -quit)"
    if [[ -z "${extracted_dir}" ]]; then
      echo "ERROR: downloaded archive has no top-level directory: ${repo_name}" >&2
      return 1
    fi

    install_component_directory "${repo_name}" "${extracted_dir}" "${target_path}" || return 1
    echo "  installed ${repo_name} from branch ${OPENFLEX_GIT_BRANCH}."
    return 0
  fi

  # A component with no local directory is part of the initial installation.
  # Download it directly; metadata and update confirmation are only needed for
  # an existing component that may have a newer remote revision.
  if ! component_is_complete "${target_path}" "${repo_name}" "${OPENFLEX_GIT_BRANCH}"; then
    echo "  local component is missing or incomplete; downloading directly."
    if [[ "${DRY_RUN}" -eq 1 ]]; then
      echo "+ curl -fL --retry 2 --connect-timeout 10 -o <temporary>/${repo_name}.zip ${archive_url}"
      echo "+ unzip -q <temporary>/${repo_name}.zip -d <temporary>"
      echo "+ install extracted component at ${target_path}"
      return 0
    fi

    temp_dir="$(mktemp -d)"
    archive_file="${temp_dir}/${repo_name}.zip"
    if ! curl -fL --retry 2 --connect-timeout 10 -o "${archive_file}" "${archive_url}"; then
      echo "ERROR: failed to download ${repo_name} from ${archive_url}" >&2
      return 1
    fi
    if ! unzip -q "${archive_file}" -d "${temp_dir}"; then
      echo "ERROR: downloaded archive is invalid: ${repo_name}" >&2
      return 1
    fi
    extracted_dir="$(find "${temp_dir}" -mindepth 1 -maxdepth 1 -type d ! -name '.*' -print -quit)"
    if [[ -z "${extracted_dir}" ]] || ! component_is_complete "${extracted_dir}" "${repo_name}" "${OPENFLEX_GIT_BRANCH}"; then
      echo "ERROR: downloaded component failed completeness check: ${repo_name}" >&2
      return 1
    fi

    install_component_directory "${repo_name}" "${extracted_dir}" "${target_path}" || return 1
    echo "  installed ${repo_name} from branch ${OPENFLEX_GIT_BRANCH}."
    return 0
  fi

  if [[ -f "${local_manifest}" ]]; then
    local_revision="$(manifest_value "${local_manifest}" revision || true)"
    [[ -n "${local_revision}" ]] || local_revision="0"
    update_policy="$(manifest_value "${local_manifest}" update_policy || true)"
    [[ -n "${update_policy}" ]] || update_policy="check_and_update"
  fi

  if [[ "${update_policy}" == "download_if_missing" ]] && component_is_complete "${target_path}" "${repo_name}" "${OPENFLEX_GIT_BRANCH}"; then
    echo "  local component exists; update policy is download_if_missing, skipping."
    return 0
  fi

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ curl -fsSL ${remote_manifest_url}"
    echo "+ compare local revision ${local_revision} with remote revision"
    if ! component_is_complete "${target_path}" "${repo_name}" "${OPENFLEX_GIT_BRANCH}"; then
      echo "  local component is missing or incomplete; would ask before downloading."
    else
      echo "  local component is structurally complete; would ask only if remote revision is newer."
    fi
    return
  fi

  require_sync_tools
  remote_manifest="$(curl -fsSL --retry 2 --connect-timeout 10 "${remote_manifest_url}")" || {
    echo "ERROR: failed to read remote component metadata: ${remote_manifest_url}" >&2
    return 1
  }
  remote_revision="$(printf '%s\n' "${remote_manifest}" | awk -F: '$1 ~ /^[[:space:]]*revision[[:space:]]*$/ {sub(/^[[:space:]]*/, "", $2); sub(/[[:space:]]*$/, "", $2); print $2; exit}')"
  if [[ -z "${remote_revision}" ]]; then
    echo "ERROR: remote metadata has no revision: ${repo_name}" >&2
    return 1
  fi
  remote_name="$(printf '%s\n' "${remote_manifest}" | awk -F: '$1 ~ /^[[:space:]]*name[[:space:]]*$/ {sub(/^[[:space:]]*/, "", $2); sub(/[[:space:]]*$/, "", $2); print $2; exit}')"
  remote_branch="$(printf '%s\n' "${remote_manifest}" | awk -F: '$1 ~ /^[[:space:]]*branch[[:space:]]*$/ {sub(/^[[:space:]]*/, "", $2); sub(/[[:space:]]*$/, "", $2); print $2; exit}')"
  if [[ "${remote_name}" != "${repo_name}" || "${remote_branch}" != "${OPENFLEX_GIT_BRANCH}" ]]; then
    echo "ERROR: remote metadata identity mismatch for ${repo_name}: name=${remote_name}, branch=${remote_branch}" >&2
    return 1
  fi

  if ! component_is_complete "${target_path}" "${repo_name}" "${OPENFLEX_GIT_BRANCH}"; then
    echo "  local component is incomplete; downloading the current branch."
  elif revision_is_newer "${local_revision}" "${remote_revision}"; then
    echo "  update available: local ${local_revision}, remote ${remote_revision}"
    if ! confirm_sync_action "Update ${repo_name} to revision ${remote_revision}?"; then
      echo "  kept local revision ${local_revision}."
      return 0
    fi
  else
    echo "  up to date at revision ${local_revision}."
    return 0
  fi

  target_real="$(cd "${SCRIPT_DIR}" && pwd)"
  if [[ -d "${target_path}" && "$(cd "${target_path}" && pwd)" == "${target_real}" ]]; then
    echo "  skipping self-update while the installer is running."
    return 0
  fi

  temp_dir="$(mktemp -d)"
  archive_file="${temp_dir}/${repo_name}.zip"
  if ! curl -fL --retry 2 --connect-timeout 10 -o "${archive_file}" "${archive_url}"; then
    echo "ERROR: failed to download ${repo_name} from ${archive_url}" >&2
    return 1
  fi
  if ! unzip -q "${archive_file}" -d "${temp_dir}"; then
    echo "ERROR: downloaded archive is invalid: ${repo_name}" >&2
    return 1
  fi
  extracted_dir="$(find "${temp_dir}" -mindepth 1 -maxdepth 1 -type d ! -name '.*' -print -quit)"
  if [[ -z "${extracted_dir}" ]] || ! component_is_complete "${extracted_dir}" "${repo_name}" "${OPENFLEX_GIT_BRANCH}"; then
    echo "ERROR: downloaded component failed completeness check: ${repo_name}" >&2
    return 1
  fi

  install_component_directory "${repo_name}" "${extracted_dir}" "${target_path}" || return 1
  echo "  installed ${repo_name} revision ${remote_revision}."
}

prepare_openflex_sources() {
  require_not_root
  require_sync_tools

  ensure_bootstrap_layout
  echo "Using OpenFlex git source:"
  echo "  org:    ${OPENFLEX_GIT_ORG}"
  echo "  branch: ${OPENFLEX_GIT_BRANCH}"

  local spec repo_name relative_path
  while IFS= read -r spec; do
    [[ -z "${spec}" ]] && continue
    repo_name="${spec%%|*}"
    relative_path="${spec#*|}"
    sync_component "${repo_name}" "${relative_path}"
  done < <(openflex_repo_specs)
}

choose_mode() {
  if [[ -n "${MODE}" ]]; then
    return
  fi

  cat <<'MENU'
Please choose an installation option:
  1. 初次安装 OpenFlex
  2. 安装桌面 GUI
  3. 安装 VR 软件
  4. 配置相机
  5. 配置雷达
  6. 仅下载/更新源码
  7. 环境安装
  8. 编译
  9. 安装 KCAN 驱动
MENU

  local choice
  read -r -p "请输入选项 [1/2/3/4/5/6/7/8/9]: " choice
  case "${choice}" in
    1)
      MODE="openflex"
      ;;
    2)
      MODE="desktop"
      ;;
    3)
      MODE="vr"
      ;;
    4)
      MODE="camera"
      ;;
    5)
      MODE="lidar"
      ;;
    6)
      MODE="sync-source"
      ;;
    7)
      MODE="environment"
      ;;
    8)
      MODE="compile"
      ;;
    9)
      MODE="kcan"
      ;;
    *)
      echo "ERROR: invalid option: ${choice}" >&2
      exit 2
      ;;
  esac
}

ensure_workspace() {
  require_dir "${WORKSPACE_DIR}/src"
}

ensure_user_camera_config() {
  local user_config_dir="${HOME}/.openflex"
  local user_camera_config="${user_config_dir}/cameras_config.yaml"

  if [[ -f "${user_camera_config}" ]]; then
    echo "Using existing OpenFlex camera config:"
    echo "  ${user_camera_config}"
    return
  fi

  echo "Creating OpenFlex user camera config:"
  echo "  ${user_camera_config}"
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ mkdir -p ${user_config_dir}"
    echo "+ generate default ${user_camera_config}"
    return
  fi

  mkdir -p "${user_config_dir}"
  cat > "${user_camera_config}" <<'EOF'
cameras:
  right_wrist:
    serial_no: ""
  left_wrist:
    serial_no: ""
  head:
    serial_no: ""
  base:
    serial_no: ""
EOF
}

configure_cameras() {
  require_not_root
  ensure_user_camera_config
  local user_camera_config="${HOME}/.openflex/cameras_config.yaml"
  local helper="${SCRIPT_DIR}/deploy_sensor_config.py"
  if [[ ! -f "${user_camera_config}" && "${DRY_RUN}" -eq 1 ]]; then
    echo "Dry run: camera config was not created, skipping interactive updates."
    return
  fi
  python3 "${helper}" camera --show
  echo "输入四路相机 SN；直接回车保持当前值。保存到 .openflex 后覆写各功能包参数，并全量编译。"
  local right_wrist="" left_wrist="" head="" base=""
  read -r -p "右腕相机 SN: " right_wrist
  read -r -p "左腕相机 SN: " left_wrist
  read -r -p "头部相机 SN: " head
  read -r -p "底盘相机 SN: " base
  local options=()
  if [[ "${DRY_RUN}" -eq 1 ]]; then options+=(--dry-run); fi
  python3 "${helper}" camera "${options[@]}" --workspace-src "${WORKSPACE_DIR}/src" --serials \
    "${right_wrist}" "${left_wrist}" "${head}" "${base}"
}

ensure_user_lidar_config() {
  local user_config_dir="${HOME}/.openflex"
  local user_lidar_config="${user_config_dir}/lidar_config.yaml"
  if [[ -f "${user_lidar_config}" ]]; then
    echo "Using existing OpenFlex lidar config: ${user_lidar_config}"
    return
  fi
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ create ${user_lidar_config} with empty deployment fields"
    return
  fi
  mkdir -p "${user_config_dir}"
  cat > "${user_lidar_config}" <<'EOF'
lidar_config_name: openflex_default_lidar
version: 1
host_network:
  ip: ""
lidars:
  mid360:
    device_ip: ""
    serial_no: ""
EOF
}

configure_lidar() {
  require_not_root
  ensure_user_lidar_config
  local user_lidar_config="${HOME}/.openflex/lidar_config.yaml"
  local helper="${SCRIPT_DIR}/deploy_sensor_config.py"
  if [[ ! -f "${user_lidar_config}" && "${DRY_RUN}" -eq 1 ]]; then
    echo "Dry run: lidar config was not created, skipping interactive updates."
    return
  fi
  echo "请先在系统网络设置中配置连接雷达的网口（192.168.1.XX/24）。"
  read -r -p "完成网口配置后，按 Enter 继续..."
  python3 "${helper}" lidar --show
  echo "直接回车保持当前值。雷达 IP 按 SN 末两位生成：末尾 73 → 192.168.1.173。"
  echo "输入完整 SN 可同时保存设备身份；仅输入末两位不会生成完整 SN。"
  local host_last="" lidar_sn=""
  read -r -p "主机 IP 尾段（1–254）: " host_last
  read -r -p "雷达完整 SN 或末两位: " lidar_sn
  local options=()
  if [[ "${DRY_RUN}" -eq 1 ]]; then options+=(--dry-run); fi
  python3 "${helper}" lidar "${options[@]}" --workspace-src "${WORKSPACE_DIR}/src" \
    --host-last "${host_last}" --lidar-sn "${lidar_sn}"
}


install_driver_debs() {
  local deb_files=()
  local expected_packages=(libgtsam-dev livox-sdk2 openflex-acados openflex-can-driver sophus)
  local deb package_name package_arch expected_package found count
  mapfile -t deb_files < <(find "${DRIVER_DIR}" -maxdepth 1 -type f -name "*.deb" | sort)

  if [[ "${#deb_files[@]}" -ne "${#expected_packages[@]}" ]]; then
    echo "ERROR: expected ${#expected_packages[@]} driver deb packages for ${PLATFORM_LABEL}, found ${#deb_files[@]} in: ${DRIVER_DIR}" >&2
    exit 1
  fi

  for deb in "${deb_files[@]}"; do
    package_name="$(dpkg-deb -f "${deb}" Package)"
    package_arch="$(dpkg-deb -f "${deb}" Architecture)"
    if [[ "${package_arch}" != "${PLATFORM_ARCH}" ]]; then
      echo "ERROR: ${deb} targets ${package_arch}, expected ${PLATFORM_ARCH}." >&2
      exit 1
    fi
    found=0
    for expected_package in "${expected_packages[@]}"; do
      if [[ "${package_name}" == "${expected_package}" ]]; then
        found=1
        break
      fi
    done
    if [[ "${found}" -ne 1 ]]; then
      echo "ERROR: unexpected driver deb package '${package_name}' in ${DRIVER_DIR}." >&2
      exit 1
    fi
  done

  for expected_package in "${expected_packages[@]}"; do
    count=0
    for deb in "${deb_files[@]}"; do
      package_name="$(dpkg-deb -f "${deb}" Package)"
      if [[ "${package_name}" == "${expected_package}" ]]; then
        ((count += 1))
      fi
    done
    if [[ "${count}" -ne 1 ]]; then
      echo "ERROR: required driver package '${expected_package}' is missing or duplicated in ${DRIVER_DIR}." >&2
      exit 1
    fi
  done

  echo "Installing driver debs:"
  printf '  %s\n' "${deb_files[@]}"
  request_sudo_for_install
  run sudo apt install --allow-downgrades --reinstall -y "${deb_files[@]}"
  run sudo ldconfig
}

install_camera_dependencies() {
  local os_codename
  local source_file
  echo "Installing camera dependencies:"
  echo "  RealSense SDK and ROS camera packages for ${ROS_DISTRO}"

  request_sudo_for_install

  if [[ "${ROS_DISTRO}" == "jazzy" ]]; then
    if [[ "${DRY_RUN}" -eq 1 ]]; then
      echo "+ disable stale /etc/apt/sources.list.d/librealsense*.list entries"
      echo "+ sudo apt update"
      echo "+ sudo apt install -y curl gnupg apt-transport-https v4l-utils"
      echo "+ sudo mkdir -p /etc/apt/keyrings"
      echo "+ curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | gpg --dearmor | sudo tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null"
      echo "+ write /etc/apt/sources.list.d/librealsense.list for ${PLATFORM_OS_VERSION}"
      echo "+ sudo apt update"
      echo "+ sudo apt install -y librealsense2-udev-rules ros-jazzy-librealsense2 ros-jazzy-realsense2-camera ros-jazzy-realsense2-description ros-jazzy-usb-cam"
      return
    fi

    for source_file in /etc/apt/sources.list.d/librealsense*.list; do
      [[ -e "${source_file}" ]] || continue
      run sudo mv "${source_file}" "${source_file}.disabled-by-openflex"
    done

    run sudo apt update
    run sudo apt install -y curl gnupg apt-transport-https v4l-utils
    run sudo mkdir -p /etc/apt/keyrings

    curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | \
      gpg --dearmor | \
      sudo tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null

    # shellcheck disable=SC1091
    . /etc/os-release
    os_codename="${VERSION_CODENAME:-}"
    if [[ -z "${os_codename}" ]]; then
      echo "ERROR: could not determine the Ubuntu codename for the RealSense apt source." >&2
      exit 1
    fi
    echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo ${os_codename} main" | \
      sudo tee /etc/apt/sources.list.d/librealsense.list > /dev/null

    run sudo apt update
    run sudo apt install -y \
      librealsense2-udev-rules \
      ros-jazzy-librealsense2 \
      ros-jazzy-realsense2-camera \
      ros-jazzy-realsense2-description \
      ros-jazzy-usb-cam
    return
  fi

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ disable stale /etc/apt/sources.list.d/librealsense*.list entries"
    echo "+ sudo apt update"
    echo "+ sudo apt install -y curl gnupg apt-transport-https lsb-release v4l-utils"
    echo "+ sudo mkdir -p /etc/apt/keyrings"
    echo "+ curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | gpg --dearmor | sudo tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null"
    echo "+ write /etc/apt/sources.list.d/librealsense.list"
    echo "+ sudo apt update"
    echo "+ sudo apt install -y librealsense2-dkms librealsense2-utils librealsense2-dev librealsense2-udev-rules ros-humble-realsense2-camera ros-humble-realsense2-description ros-humble-usb-cam"
    return
  fi

  # A stale RealSense source can make the prerequisite apt update fail before this
  # function gets a chance to refresh its signing key. Rebuild the source below.
  local source_file
  for source_file in /etc/apt/sources.list.d/librealsense*.list; do
    [[ -e "${source_file}" ]] || continue
    run sudo mv "${source_file}" "${source_file}.disabled-by-openflex"
  done

  run sudo apt update
  run sudo apt install -y curl gnupg apt-transport-https lsb-release v4l-utils
  run sudo mkdir -p /etc/apt/keyrings

  curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | \
    gpg --dearmor | \
    sudo tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null

  echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo $(lsb_release -cs) main" | \
    sudo tee /etc/apt/sources.list.d/librealsense.list > /dev/null

  run sudo apt update
  run sudo apt install -y \
    librealsense2-dkms \
    librealsense2-utils \
    librealsense2-dev \
    librealsense2-udev-rules \
    ros-humble-realsense2-camera \
    ros-humble-realsense2-description \
    ros-humble-usb-cam
}

install_system_build_dependencies() {
  local apt_packages=(
    ros-humble-moveit
    ros-humble-gripper-controllers
    ros-humble-position-controllers
    ros-humble-joint-state-broadcaster
    ros-humble-joint-trajectory-controller
    ros-humble-xacro
    ros-humble-hardware-interface
    ros-humble-controller-manager
    ros-humble-ros2controlcli
    ros-humble-moveit-plugins
    ros-humble-moveit-ros-perception
    ros-humble-pinocchio
    ros-humble-nav2-core
    ros-humble-nav2-planner
    ros-humble-nav2-controller
    ros-humble-nav2-bt-navigator
    ros-humble-nav2-lifecycle-manager
    ros-humble-nav2-map-server
    ros-humble-nav2-rviz-plugins
    ros-humble-navigation2
    ros-humble-rtabmap-ros
    ros-humble-imu-filter-madgwick
    libxtensor-dev
    ros-humble-robot-localization
    ros-humble-ublox-gps
    ros-humble-message-filters
    ros-humble-cv-bridge
    ros-humble-image-transport
    ros-humble-pcl-ros
    qtbase5-dev
    libxcb-cursor0
    libxcb-xinerama0
    libxcb-icccm4
    libxcb-keysyms1
    libxcb-render-util0
    can-utils
    git
    python3-vcstool
    python3-pip
    python3-yaml
    python3-tk
    python3-websockets
  )
  local python_packages=(
    python-can
    PySide6==6.11.2
    openarmx_arm_driver
    casadi
    numpy==1.26.4
    typing_extensions
  )

  echo "Installing OpenFlex system build dependencies:"
  printf '  %s\n' "${apt_packages[@]}"
  request_sudo_for_install

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo apt update -y"
    echo "+ sudo apt-get install -y ${apt_packages[*]}"
    echo "+ python3 -m pip install -i ${PYPI_INDEX_URL} ${python_packages[*]}"
    return
  fi

  run sudo apt update -y
  run sudo apt-get install -y "${apt_packages[@]}"

  echo "Installing OpenFlex Python build dependencies from:"
  echo "  ${PYPI_INDEX_URL}"
  printf '  %s\n' "${python_packages[@]}"
  python3 -m pip install -i "${PYPI_INDEX_URL}" "${python_packages[@]}"
}

install_jazzy_system_build_dependencies() {
  local apt_packages=(
    ros-jazzy-moveit
    ros-jazzy-gripper-controllers
    ros-jazzy-position-controllers
    ros-jazzy-joint-state-broadcaster
    ros-jazzy-joint-trajectory-controller
    ros-jazzy-xacro
    ros-jazzy-hardware-interface
    ros-jazzy-controller-manager
    ros-jazzy-ros2controlcli
    ros-jazzy-moveit-plugins
    ros-jazzy-moveit-ros-perception
    ros-jazzy-pinocchio
    ros-jazzy-nav2-core
    ros-jazzy-nav2-planner
    ros-jazzy-nav2-controller
    ros-jazzy-nav2-bt-navigator
    ros-jazzy-nav2-lifecycle-manager
    ros-jazzy-nav2-map-server
    ros-jazzy-nav2-rviz-plugins
    ros-jazzy-robot-localization
    ros-jazzy-ublox-gps
    ros-jazzy-message-filters
    ros-jazzy-cv-bridge
    ros-jazzy-image-transport
    ros-jazzy-pcl-ros
    qtbase5-dev
    libxcb-cursor0
    libxcb-xinerama0
    libxcb-icccm4
    libxcb-keysyms1
    libxcb-render-util0
    can-utils
    git
    python3-vcstool
    python3-pip
    python3-yaml
    python3-tk
    python3-websockets
  )
  local python_packages=(
    python-can
    pyside6
    openarmx_arm_driver
    casadi
    numpy==1.26.4
    typing_extensions
  )

  echo "Installing OpenFlex Jazzy/Jetson system build dependencies from configured apt sources:"
  printf '  %s\n' "${apt_packages[@]}"
  request_sudo_for_install

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo apt update"
    echo "+ sudo apt-get install -y ${apt_packages[*]}"
    echo "+ python3 -m pip install --user --break-system-packages -i ${PYPI_INDEX_URL} ${python_packages[*]}"
    return
  fi

  run sudo apt update
  run sudo apt-get install -y "${apt_packages[@]}"

  echo "Installing OpenFlex Python build dependencies from:"
  echo "  ${PYPI_INDEX_URL}"
  printf '  %s\n' "${python_packages[@]}"
  python3 -m pip install --user --break-system-packages -i "${PYPI_INDEX_URL}" "${python_packages[@]}"
}

install_python_drivers() {
  local whl_files=()
  local python_deps=(
    "numpy==1.26.4"
    "PyYAML==6.0.3"
    "python-can==4.6.1"
  )
  mapfile -t whl_files < <(find "${DRIVER_DIR}" -maxdepth 1 -type f -name "*.whl" | sort)

  if [[ "${#whl_files[@]}" -ne 1 ]]; then
    echo "ERROR: expected exactly one Python driver wheel for ${PLATFORM_LABEL}, found ${#whl_files[@]} in: ${DRIVER_DIR}" >&2
    exit 1
  fi

  echo "Installing Python driver packages:"
  printf '  %s\n' "${whl_files[@]}"
  echo "Installing Python driver dependencies from:"
  echo "  ${PYPI_INDEX_URL}"
  printf '  %s\n' "${python_deps[@]}"

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    if [[ "${ROS_DISTRO}" == "jazzy" ]]; then
      echo "+ pip3 install --user --break-system-packages -i ${PYPI_INDEX_URL} --prefer-binary --only-binary=:all: --no-deps ${python_deps[*]}"
      echo "+ pip3 install --user --break-system-packages --force-reinstall --no-deps ${whl_files[*]}"
    else
      echo "+ pip3 install --user -i ${PYPI_INDEX_URL} --prefer-binary --only-binary=:all: --no-deps ${python_deps[*]}"
      echo "+ pip3 install --user --force-reinstall --no-deps ${whl_files[*]}"
    fi
    return
  fi

  # Install dependencies first with pinned compatibility, then install local
  # OpenFlex wheels without letting pip resolve the pinocchio/NumPy dependency
  # chain. That chain is shared with ROS/teleop packages and must not be
  # rewritten by this installer.
  if [[ "${ROS_DISTRO}" == "jazzy" ]]; then
    pip3 install --user --break-system-packages -i "${PYPI_INDEX_URL}" --prefer-binary --only-binary=:all: --no-deps "${python_deps[@]}"
    pip3 install --user --break-system-packages --force-reinstall --no-deps "${whl_files[@]}"
  else
    pip3 install --user -i "${PYPI_INDEX_URL}" --prefer-binary --only-binary=:all: --no-deps "${python_deps[@]}"
    pip3 install --user --force-reinstall --no-deps "${whl_files[@]}"
  fi

  if [[ $? -eq 0 ]]; then
    echo "✓ Python drivers installed successfully"
  else
    echo "ERROR: Failed to install Python drivers" >&2
    exit 1
  fi
}

install_vr_software() {
  local apk_dir="${OPENFLEX_ROOT}/openflex_vr_apk/apk"
  local pico_apk="${apk_dir}/pico/OpenFlex.apk"
  local quest_apk="${apk_dir}/quest/openflex-vr-quest.apk"
  local apk_path=""
  local answer
  local device_choice

  require_not_root
  echo "请选择要安装的 VR 软件:"
  echo "  1. Pico"
  echo "  2. Quest"
  read -r -p "请输入选项 [1/2]: " device_choice
  case "${device_choice}" in
    1|pico|Pico|PICO)
      apk_path="${pico_apk}"
      ;;
    2|quest|Quest|QUEST)
      apk_path="${quest_apk}"
      ;;
    *)
      echo "ERROR: invalid VR device option: ${device_choice}" >&2
      exit 2
      ;;
  esac
  require_file "${apk_path}"

  echo "安装 VR 软件前，请先确认已使用 USB 3.0 线连接主机与 VR 设备。"
  read -r -p "是否已经连接？[yes/no]: " answer
  case "${answer,,}" in
    yes|y)
      ;;
    *)
      echo "已取消 VR 软件安装。"
      exit 0
      ;;
  esac

  if command -v adb >/dev/null 2>&1; then
    echo "adb is already installed: $(command -v adb)"
  else
    request_sudo_for_install
    run sudo apt install -y adb
  fi
  run adb install "${apk_path}"
}

detect_kernel_gcc_binary() {
  local gcc_version=""
  local config_file="/boot/config-$(uname -r)"

  if [[ -f "${config_file}" ]]; then
    gcc_version="$(grep -E '^CONFIG_GCC_VERSION=' "${config_file}" | head -n1 | cut -d= -f2 || true)"
  fi

  case "${gcc_version}" in
    120300|12*)
      printf '%s\n' "gcc-12"
      ;;
    110*|11*)
      printf '%s\n' "gcc-11"
      ;;
    100*|10*)
      printf '%s\n' "gcc-10"
      ;;
    *)
      printf '%s\n' "gcc"
      ;;
  esac
}

install_kcan_dependencies() {
  local kernel_release
  local gcc_bin
  local apt_packages

  kernel_release="$(uname -r)"
  gcc_bin="$(detect_kernel_gcc_binary)"
  apt_packages=(
    build-essential
    g++
    dkms
    wget
    unzip
    libpopt-dev
    "linux-headers-${kernel_release}"
  )

  if [[ "${gcc_bin}" != "gcc" ]]; then
    apt_packages+=("${gcc_bin}")
  fi

  echo "Installing KCAN dependencies:"
  printf '  %s\n' "${apt_packages[@]}"
  request_sudo_for_install

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo apt update"
    echo "+ sudo apt install -y ${apt_packages[*]}"
    return
  fi

  run sudo apt update
  run sudo apt install -y "${apt_packages[@]}"
}

maybe_uninstall_pcan_driver() {
  local answer
  local pcan_dir=""

  echo "如曾安装 PCAN 驱动，建议先卸载，避免和 KCAN 冲突。"
  read -r -p "是否需要卸载 PCAN 驱动？[yes/no]: " answer
  case "${answer,,}" in
    yes|y)
      ;;
    *)
      echo "跳过 PCAN 驱动卸载。"
      return
      ;;
  esac

  echo "Checking PCAN driver after user confirmation..."
  if lsmod | grep -q '^pcan\b'; then
    run sudo modprobe -r pcan
  else
    echo "pcan kernel module is not loaded."
  fi

  pcan_dir="$(find "${HOME}" -maxdepth 2 -type d -name 'peak-linux-driver-*' | sort | tail -n1 || true)"
  if [[ -z "${pcan_dir}" ]]; then
    echo "No peak-linux-driver-* directory found under ${HOME}; skipping PCAN make uninstall."
    return
  fi

  echo "Uninstalling PCAN driver from:"
  echo "  ${pcan_dir}"
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo make -C ${pcan_dir} uninstall"
    return
  fi
  run sudo make -C "${pcan_dir}" uninstall
}

prepare_kcan_sdk() {
  echo "Preparing KCAN SDK:"
  echo "  zip: ${KCAN_SDK_ZIP}"
  echo "  dir: ${KCAN_SDK_DIR}"

  if [[ -d "${KCAN_SDK_DIR}" ]]; then
    echo "Using existing KCAN SDK directory."
    return
  fi

  if [[ ! -f "${KCAN_SDK_ZIP}" ]]; then
    echo "Downloading KCAN SDK:"
    echo "  ${KCAN_SDK_URL}"
    if [[ "${DRY_RUN}" -eq 1 ]]; then
      echo "+ wget -O ${KCAN_SDK_ZIP} ${KCAN_SDK_URL}"
    else
      run wget -O "${KCAN_SDK_ZIP}" "${KCAN_SDK_URL}"
    fi
  else
    echo "Using existing KCAN SDK zip."
  fi

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ unzip -o ${KCAN_SDK_ZIP} -d ${HOME}"
    return
  fi

  run unzip -o "${KCAN_SDK_ZIP}" -d "${HOME}"
  require_dir "${KCAN_SDK_DIR}"
}

build_kcan_sdk_once() {
  echo "Building KCAN SDK once:"
  echo "  ${KCAN_SDK_DIR}"

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo sed -i 's/-ftrivial-auto-var-init=zero//g' /usr/src/linux-headers-$(uname -r)/Makefile"
    echo "+ sudo chmod +x ${KCAN_SDK_DIR}/build.sh"
    echo "+ (cd ${KCAN_SDK_DIR} && ./build.sh)"
    return
  fi

  require_dir "${KCAN_SDK_DIR}"
  require_file "${KCAN_SDK_DIR}/build.sh"

  run sudo sed -i 's/-ftrivial-auto-var-init=zero//g' "/usr/src/linux-headers-$(uname -r)/Makefile"
  run sudo chmod +x "${KCAN_SDK_DIR}/build.sh"
  (cd "${KCAN_SDK_DIR}" && ./build.sh)
}

write_kcan_initial_dkms_conf() {
  echo "Creating the initial KCAN DKMS config from the reference procedure:"
  echo "  ${KCAN_DKMS_SRC}/dkms.conf"

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo mkdir -p ${KCAN_DKMS_SRC}"
    echo "+ sudo tee ${KCAN_DKMS_SRC}/dkms.conf"
    return
  fi

  run sudo mkdir -p "${KCAN_DKMS_SRC}"
  cat << 'EOF' | sudo tee "${KCAN_DKMS_SRC}/dkms.conf" >/dev/null
PACKAGE_NAME="kunhong-linux-driver"
PACKAGE_VERSION="8.20.0"
CLEAN="make clean"
MAKE[0]="sed -i 's/-ftrivial-auto-var-init=zero//g' /usr/src/linux-headers-${kernelver}/Makefile 2>/dev/null || true; make DKMS_KERNEL_DIR=$kernel_source_dir MOD=MODVERSIONS PAR=NO_PARPORT_SUBSYSTEM USB=USB_SUPPORT PCI=PCI_SUPPORT PCIEC=PCIEC_SUPPORT ISA=ISA_SUPPORT DNG=NO_DONGLE_SUPPORT PCC=NO_PCCARD_SUPPORT NET=NETDEV_SUPPORT RT=NO_RT"
BUILT_MODULE_NAME[0]="kcan"
BUILT_MODULE_LOCATION[0]="."
DEST_MODULE_LOCATION[0]="/updates"
AUTOINSTALL="yes"
EOF
}

write_kcan_final_dkms_conf() {
  echo "Writing the final KCAN DKMS config from the reference procedure:"
  echo "  ${KCAN_DKMS_SRC}/dkms.conf"

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo tee ${KCAN_DKMS_SRC}/dkms.conf"
    return
  fi

  cat << 'EOF' | sudo tee "${KCAN_DKMS_SRC}/dkms.conf" >/dev/null
PACKAGE_NAME="kunhong-linux-driver"
PACKAGE_VERSION="8.20.0"
CLEAN="make clean"
# 优化：仅修改当前编译目录的临时Makefile（不改动系统文件），同时指定正确的源码路径
MAKE[0]="cd ${dkms_tree}/${PACKAGE_NAME}/${PACKAGE_VERSION}/source; sed -i 's/-ftrivial-auto-var-init=zero//g' /usr/src/linux-headers-${kernelver}/Makefile 2>/dev/null || true; make DKMS_KERNEL_DIR=${kernel_source_dir} MOD=MODVERSIONS PAR=NO_PARPORT_SUBSYSTEM USB=USB_SUPPORT PCI=PCI_SUPPORT PCIEC=PCIEC_SUPPORT ISA=ISA_SUPPORT DNG=NO_DONGLE_SUPPORT PCC=NO_PCCARD_SUPPORT NET=NETDEV_SUPPORT RT=NO_RT"
BUILT_MODULE_NAME[0]="kcan"
BUILT_MODULE_LOCATION[0]="."
DEST_MODULE_LOCATION[0]="/updates"
AUTOINSTALL="yes"
EOF
}

install_kcan_dkms() {
  local driver_src="${KCAN_SDK_DIR}/driver"

  echo "Installing KCAN DKMS source:"
  echo "  ${KCAN_DKMS_SRC}"
  request_sudo_for_install

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ sudo mkdir -p ${KCAN_DKMS_SRC}"
    echo "+ sudo cp -r ${driver_src}/* ${KCAN_DKMS_SRC}/"
    write_kcan_final_dkms_conf
    echo "+ sudo dkms add -m ${KCAN_DKMS_NAME} -v ${KCAN_DKMS_VERSION}"
    echo "+ sudo dkms build -m ${KCAN_DKMS_NAME} -v ${KCAN_DKMS_VERSION}"
    echo "+ sudo dkms install -m ${KCAN_DKMS_NAME} -v ${KCAN_DKMS_VERSION}"
    echo "+ dkms status"
    return
  fi

  require_dir "${driver_src}"

  run sudo mkdir -p "${KCAN_DKMS_SRC}"
  run sudo cp -r "${driver_src}/"* "${KCAN_DKMS_SRC}/"
  write_kcan_final_dkms_conf

  run sudo dkms add -m "${KCAN_DKMS_NAME}" -v "${KCAN_DKMS_VERSION}"
  run sudo dkms build -m "${KCAN_DKMS_NAME}" -v "${KCAN_DKMS_VERSION}"
  run sudo dkms install -m "${KCAN_DKMS_NAME}" -v "${KCAN_DKMS_VERSION}"
  run dkms status
}

verify_kcan_loaded() {
  echo "Loading KCAN kernel module..."
  run sudo modprobe kcan

  echo "Verifying KCAN kernel module:"
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ lsmod | grep kcan"
    echo "+ ip link show"
    return
  fi

  if lsmod | grep -q '^kcan\b'; then
    lsmod | grep '^kcan\b'
  else
    echo "ERROR: KCAN verification failed: lsmod does not contain kcan." >&2
    exit 1
  fi

  echo
  echo "CAN interface information (reference only; final KCAN check is lsmod):"
  ip link show
}

enable_kcan_autoload() {
  echo "Enabling KCAN autoload:"
  echo "  /etc/modules-load.d/kcan.conf"

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ echo kcan | sudo tee /etc/modules-load.d/kcan.conf"
    return
  fi

  echo "kcan" | sudo tee /etc/modules-load.d/kcan.conf >/dev/null
}

install_kcan_driver() {
  require_not_root

  install_kcan_dependencies
  prepare_kcan_sdk
  build_kcan_sdk_once
  write_kcan_initial_dkms_conf
  install_kcan_dkms
  verify_kcan_loaded
  enable_kcan_autoload

  echo
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "KCAN driver dry-run completed."
  else
    echo "KCAN driver installed successfully."
  fi
  echo "Final verification standard: lsmod contains kcan."
}

check_installed_driver_paths() {
  local ros_prefix="/opt/ros/${ROS_DISTRO}"
  local need_acados=0 need_livox=0 need_openarmx_can=0 need_openflex_can=0
  local package_name config_path
  for package_name in "$@"; do
    case "${package_name}" in
      nmpc_controller) need_acados=1 ;;
      livox_ros_driver2) need_livox=1 ;;
      openarmx_hardware|openarmx_head_hardware|openarmx_hand_hardware) need_openarmx_can=1 ;;
      swerve_hardware|lift_slide_driver) need_openflex_can=1 ;;
    esac
  done
  echo "Checking installed driver dependency paths..."

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    if [[ "${need_acados}" -eq 1 ]]; then
      echo "+ check /opt/openflex/acados/include and /opt/openflex/acados/lib/libacados.so"
    fi
    if [[ "${need_livox}" -eq 1 ]]; then
      echo "+ check /usr/local/include/livox_lidar_api.h and /usr/local/lib/liblivox_lidar_sdk_shared.so"
    fi
    if [[ "${need_openarmx_can}" -eq 1 ]]; then
      echo "+ check openarmx_can CMake config under ${ros_prefix}, /usr/share or /usr/lib"
    fi
    if [[ "${need_openflex_can}" -eq 1 ]]; then
      echo "+ check openflex_can CMake config under ${ros_prefix}, /usr/share or /usr/lib"
    fi
    return
  fi

  if [[ "${need_acados}" -eq 1 ]] && [[ ! -d /opt/openflex/acados/include || ! -f /opt/openflex/acados/lib/libacados.so ]]; then
    echo "ERROR: acados not found. Expected /opt/openflex/acados from openflex-acados_*.deb." >&2
    exit 1
  fi

  if [[ "${need_livox}" -eq 1 ]]; then
    require_file /usr/local/include/livox_lidar_api.h
    require_file /usr/local/lib/liblivox_lidar_sdk_shared.so
  fi

  local openarmx_can_ok=$((1 - need_openarmx_can))
  for config_path in \
    "${ros_prefix}/share/openarmx_can/cmake/openarmx_canConfig.cmake" \
    "${ros_prefix}/lib/cmake/openarmx_can/openarmx_canConfig.cmake" \
    "${ros_prefix}/lib/cmake/OpenArmXCAN/OpenArmXCANConfig.cmake" \
    /usr/share/openarmx_can/cmake/openarmx_canConfig.cmake \
    /usr/lib/cmake/openarmx_can/openarmx_canConfig.cmake \
    /usr/lib/x86_64-linux-gnu/cmake/OpenArmXCAN/OpenArmXCANConfig.cmake; do
    if [[ -f "${config_path}" ]]; then
      openarmx_can_ok=1
      break
    fi
  done
  if [[ "${openarmx_can_ok}" -ne 1 ]]; then
    echo "ERROR: openarmx_can CMake config was not found under ${ros_prefix}, /usr/share or /usr/lib." >&2
    exit 1
  fi

  local openflex_can_ok=$((1 - need_openflex_can))
  for config_path in \
    "${ros_prefix}/share/openflex_can/cmake/openflex_canConfig.cmake" \
    "${ros_prefix}/lib/cmake/openflex_can/openflex_canConfig.cmake" \
    /usr/share/openflex_can/cmake/openflex_canConfig.cmake \
    /usr/lib/cmake/openflex_can/openflex_canConfig.cmake \
    /usr/lib/x86_64-linux-gnu/cmake/openflex_can/openflex_canConfig.cmake; do
    if [[ -f "${config_path}" ]]; then
      openflex_can_ok=1
      break
    fi
  done
  if [[ "${openflex_can_ok}" -ne 1 ]]; then
    echo "ERROR: openflex_can CMake config was not found under ${ros_prefix}, /usr/share or /usr/lib." >&2
    exit 1
  fi
}

desktop_dir() {
  if [[ -n "${XDG_DESKTOP_DIR:-}" ]]; then
    printf '%s\n' "${XDG_DESKTOP_DIR}"
  elif [[ -d "${HOME}/桌面" ]]; then
    printf '%s\n' "${HOME}/桌面"
  else
    printf '%s\n' "${HOME}/Desktop"
  fi
}

create_desktop_launcher() {
  local icon_path="${WORKSPACE_DIR}/src/openflex_integrated/openflex_gui/openflex_gui/openflex_vr.svg"
  local desktop_path

  require_file "${icon_path}"
  desktop_path="$(desktop_dir)/OpenFlex控制台.desktop"

  echo "Creating desktop launcher:"
  echo "  ${desktop_path}"

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "+ mkdir -p $(dirname "${desktop_path}")"
    echo "+ write ${desktop_path}"
    echo "+ chmod +x ${desktop_path}"
    return
  fi

  mkdir -p "$(dirname "${desktop_path}")"
  {
    printf '%s\n' '[Desktop Entry]'
    printf '%s\n' 'Version=1.0'
    printf '%s\n' 'Type=Application'
    printf '%s\n' 'Name=OpenFlex 控制台'
    printf 'Exec=bash -c "source %q && source %q && ros2 run openflex_gui openflex_gui"\n' \
      "${ROS_SETUP}" \
      "${WORKSPACE_DIR}/install/setup.bash"
    printf 'Icon=%s\n' "${icon_path}"
    printf '%s\n' 'Terminal=false'
    printf '%s\n' 'Categories=Robotics;'
  } > "${desktop_path}"
  chmod +x "${desktop_path}"
}

build_openflex_workspace() {
  local package_list
  if ! package_list="$(colcon list --base-paths src --topological-order --names-only)"; then
    echo "ERROR: package discovery failed; workspace build was not started." >&2
    return 1
  fi
  if [[ -z "${package_list}" ]]; then
    echo "No ROS packages found under ${WORKSPACE_DIR}/src; nothing to build."
    return
  fi
  local packages=()
  mapfile -t packages <<< "${package_list}"

  echo
  echo "Workspace: ${WORKSPACE_DIR}"
  echo "Discovered ${#packages[@]} ROS packages (dependency order):"
  printf '  %s\n' "${packages[@]}"
  echo "Absent modules and packages marked COLCON_IGNORE are omitted."
  check_installed_driver_paths "${packages[@]}"

  run colcon build \
    --base-paths src \
    --packages-select "${packages[@]}" \
    --parallel-workers "${PARALLEL_WORKERS}" \
    --cmake-args -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"

  if [[ "${DRY_RUN}" -eq 0 ]]; then
    source_if_exists "${WORKSPACE_DIR}/install/setup.bash"
  fi
}

install_openflex_environment() {
  if [[ "${SKIP_INSTALL}" -eq 0 ]]; then
    require_dir "${DRIVER_DIR}"
    install_camera_dependencies
    if [[ "${ROS_DISTRO}" == "jazzy" ]]; then
      install_jazzy_system_build_dependencies
    else
      install_system_build_dependencies
    fi
    install_driver_debs
    install_python_drivers
  else
    echo "Skipping system/deb/Python install."
  fi
}

install_openflex() {
  require_not_root
  prepare_openflex_sources
  ensure_workspace
  cd "${WORKSPACE_DIR}"

  ensure_user_camera_config
  ensure_user_lidar_config

  install_openflex_environment

  if [[ "${DRY_RUN}" -eq 0 ]]; then
    source_required "${ROS_SETUP}"
    source_if_exists "${WORKSPACE_DIR}/install/setup.bash"
  else
    echo "+ source ${ROS_SETUP}"
    echo "+ source ${WORKSPACE_DIR}/install/setup.bash if it exists"
  fi

  if [[ "${SKIP_BUILD}" -eq 1 ]]; then
    echo "Skipping colcon build."
    if [[ "${SKIP_DESKTOP}" -eq 0 ]]; then
      create_desktop_launcher
    else
      echo "Skipping desktop launcher."
    fi
    exit 0
  fi

  build_openflex_workspace

  if [[ "${SKIP_DESKTOP}" -eq 0 ]]; then
    create_desktop_launcher
  else
    echo "Skipping desktop launcher."
  fi

  echo
  echo "Done. Workspace setup:"
  echo "  source ${WORKSPACE_DIR}/install/setup.bash"
}

install_openflex_environment_only() {
  require_not_root
  ensure_workspace
  cd "${WORKSPACE_DIR}"

  install_openflex_environment

  echo
  echo "OpenFlex environment installation completed."
}

compile_openflex() {
  require_not_root
  ensure_workspace
  cd "${WORKSPACE_DIR}"

  if [[ "${DRY_RUN}" -eq 0 ]]; then
    source_required "${ROS_SETUP}"
    source_if_exists "${WORKSPACE_DIR}/install/setup.bash"
  else
    echo "+ source ${ROS_SETUP}"
    echo "+ source ${WORKSPACE_DIR}/install/setup.bash if it exists"
  fi

  build_openflex_workspace

  echo
  echo "Done. Workspace setup:"
  echo "  source ${WORKSPACE_DIR}/install/setup.bash"
}

install_desktop_gui() {
  require_not_root
  require_dir "${WORKSPACE_DIR}/src"
  create_desktop_launcher
}

sync_sources_only() {
  prepare_openflex_sources
  echo
  echo "Source repositories are ready under:"
  echo "  ${WORKSPACE_DIR}/src"
}

main() {
  choose_mode
  case "${MODE}" in
    environment|openflex)
      select_platform
      ;;
    compile|camera|lidar)
      # Camera/lidar edits rewrite package parameters and end with a full build.
      if [[ "${PLATFORM_OPTION_SET}" -eq 1 ]]; then
        echo "ERROR: --${MODE} detects the host platform automatically; do not pass --platform." >&2
        exit 2
      fi
      auto_detect_platform
      ;;
    *)
      if [[ "${PLATFORM_OPTION_SET}" -eq 1 ]]; then
        echo "ERROR: --platform is only valid with --env/--environment or --openflex." >&2
        exit 2
      fi
      ;;
  esac
  case "${MODE}" in
    openflex)
      install_openflex
      ;;
    desktop)
      install_desktop_gui
      ;;
    vr)
      install_vr_software
      ;;
    camera)
      configure_cameras
      echo "相机 SN 已写入各功能包参数，开始全量编译工作空间…"
      compile_openflex
      ;;
    lidar)
      configure_lidar
      echo "雷达 IP 已写入各功能包参数，开始全量编译工作空间…"
      compile_openflex
      ;;
    environment)
      install_openflex_environment_only
      ;;
    compile)
      compile_openflex
      ;;
    kcan)
      install_kcan_driver
      ;;
    sync-source)
      sync_sources_only
      ;;
    *)
      echo "ERROR: invalid mode: ${MODE}" >&2
      exit 2
      ;;
  esac
}

main "$@"
