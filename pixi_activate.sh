#!/usr/bin/env bash
export ERL_QUAD_GAZEBO_PATH="$PIXI_PROJECT_ROOT"

PKG="$PIXI_PROJECT_ROOT/ros_ws/src/erl_quad_gazebo"

export GZ_SIM_RESOURCE_PATH="$PKG/models:$PKG/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export IGN_GAZEBO_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH"

export QT_QPA_PLATFORM=xcb
unset QT_STYLE_OVERRIDE QT_QPA_PLATFORMTHEME QT_IM_MODULE
export XDG_CACHE_HOME="$PIXI_PROJECT_ROOT/.cache"
if [ -n "${CONDA_PREFIX:-}" ] && [ -f "$CONDA_PREFIX/etc/fonts/fonts.conf" ]; then
  export FONTCONFIG_FILE="$CONDA_PREFIX/etc/fonts/fonts.conf"
fi
