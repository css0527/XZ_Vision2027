#!/usr/bin/env bash
# 自瞄运行模式切换：开机自启服务 <-> 手动调试
# 用法: tools/vision_mode.sh {auto|manual|status|log|disable|enable}

SERVICE="xz_vision.service"

case "$1" in
    auto)
        # 切回自启模式：立即启动服务
        sudo systemctl start "$SERVICE" && systemctl --no-pager status "$SERVICE" | head -5
        ;;
    manual)
        # 手动调试：停止服务，释放相机和串口（重启电脑后仍会自启）
        sudo systemctl stop "$SERVICE"
        echo "服务已停止，可手动运行 ./start_vision.sh 或 ros2 launch 调试"
        echo "调试结束后执行: $0 auto"
        ;;
    status)
        systemctl --no-pager status "$SERVICE" | head -12
        echo "开机自启: $(systemctl is-enabled "$SERVICE")"
        ;;
    log)
        # 实时查看服务日志
        journalctl -u "$SERVICE" -f -n 50
        ;;
    disable)
        # 关闭开机自启并停止服务（长期调试用）
        sudo systemctl disable --now "$SERVICE"
        ;;
    enable)
        # 恢复开机自启并立即启动
        sudo systemctl enable --now "$SERVICE"
        ;;
    *)
        echo "用法: $0 {auto|manual|status|log|disable|enable}"
        echo "  auto     启动自瞄服务"
        echo "  manual   停止服务，进入手动调试（下次开机仍自启）"
        echo "  status   查看服务状态和是否开机自启"
        echo "  log      实时查看服务日志"
        echo "  disable  关闭开机自启并停止服务"
        echo "  enable   恢复开机自启并立即启动"
        exit 1
        ;;
esac
