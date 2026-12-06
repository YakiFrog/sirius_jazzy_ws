#!/bin/bash
trap 'echo ""; echo "Ctrl + Cが押されましたが、ウィンドウは閉じません"' 2
cd ~/sirius_jazzy_ws

WAYPOINTS_DIR="${HOME}/sirius_jazzy_ws/maps_waypoints/waypoints"
LAST_WAYPOINT_STATE="${HOME}/.sirius_mv_goal_last_waypoint"

remember_waypoints() {
    local path=$1 temp
    [[ -f "$path" ]] || return 0
    temp=$(mktemp "${LAST_WAYPOINT_STATE}.XXXXXX") || return 1
    if printf '%s\n' "$path" >"$temp" && mv -fT -- "$temp" "$LAST_WAYPOINT_STATE"; then
        return 0
    fi
    rm -f -- "$temp"
    return 1
}

# ウェイポイントファイルを選択
select_waypoints() {
    local -a wp_files
    local previous="" wp_name selection i previous_choice=0
    if [[ -r "$LAST_WAYPOINT_STATE" ]]; then
        IFS= read -r previous <"$LAST_WAYPOINT_STATE"
    fi
    echo "========================================="
    echo "  利用可能なウェイポイントファイル一覧"
    echo "========================================="
    
    mapfile -d '' -t wp_files < <(find "$WAYPOINTS_DIR" -name "*.yaml" -type f -print0 | sort -z)
    
    if [ ${#wp_files[@]} -eq 0 ]; then
        echo "エラー: $WAYPOINTS_DIR にウェイポイントファイルが見つかりません"
        return 1
    fi
    
    for i in "${!wp_files[@]}"; do
        wp_name=${wp_files[$i]#"$WAYPOINTS_DIR"/}
        wp_name=${wp_name%.yaml}
        if [[ "${wp_files[$i]}" == "$previous" ]]; then
            previous_choice=$((i+1))
        fi
        if [[ "${wp_files[$i]}" != "$previous" ]]; then
            printf '  [%d] %s\n' "$((i+1))" "$wp_name"
        elif [[ -t 1 && ${TERM:-} != dumb && ! -v NO_COLOR ]]; then
            printf '  \033[1;36m[%d] %s  前回\033[0m\n' "$((i+1))" "$wp_name"
        else
            printf '  [%d] %s  前回\n' "$((i+1))" "$wp_name"
        fi
    done
    
    echo "========================================="
    echo -n "番号を入力 (0: 前回、空欄: waypoints): "
    IFS= read -r selection || return 2
    
    # 空入力の場合はデフォルト
    if [ -z "$selection" ]; then
        selected_waypoints="$WAYPOINTS_DIR/waypoints.yaml"
        return 0
    fi
    if [[ "$selection" == 0 ]]; then
        if (( previous_choice == 0 )) || [[ ! -f "$previous" ]]; then
            echo "前回のウェイポイントが見つかりません。一覧から選んでください。"
            return 1
        fi
        selection=$previous_choice
    fi
    
    if [[ ! "$selection" =~ ^[0-9]+$ ]] || [ "$selection" -lt 1 ] || [ "$selection" -gt ${#wp_files[@]} ]; then
        echo "エラー: 無効な選択です"
        return 1
    fi
    
    selected_waypoints="${wp_files[$((10#$selection-1))]}"
    echo "選択されたウェイポイント: ${selected_waypoints#"$WAYPOINTS_DIR"/}"
    echo ""
}

while : ;do
    source install/setup.bash
    
    # ウェイポイントファイルを選択
    selected_waypoints=""
    select_waypoints
    selection_status=$?
    
    if [ "$selection_status" -eq 2 ]; then
        exit 0
    fi
    if [ "$selection_status" -ne 0 ]; then
        echo "ウェイポイントの選択がキャンセルされました"
        continue
    fi
    
    echo -n "開始するウェイポイント番号 (デフォルト: 1): "
    read -r waypoint_number || exit 0
    count="${waypoint_number:-1}"
    
    echo -n "到達判定距離閾値 (m, デフォルト: 2.0): "
    read -r threshold_input || exit 0
    threshold="${threshold_input:-2.0}"
    
    echo -n "無限ループしますか？ (y/N, デフォルト: N): "
    read -r loop_selection || exit 0
    
    loop_arg=""
    if [[ "$loop_selection" =~ ^[yY]$ ]]; then
        loop_arg="--loop"
    fi
    
    echo ""
    echo "ウェイポイントファイル: ${selected_waypoints#"$WAYPOINTS_DIR"/}"
    echo "開始インデックス: $count"
    echo "到達判定距離閾値: ${threshold} m"
    if [ -n "$loop_arg" ]; then
        echo "動作モード: 無限ループ"
    else
        echo "動作モード: 通常（1回のみ）"
    fi
    echo ""
    
    remember_waypoints "$selected_waypoints" || echo "前回のウェイポイントを保存できませんでした。" >&2
    ros2 run sirius_navigation move_goal --waypoints "$selected_waypoints" --count "$count" --threshold "$threshold" $loop_arg
done
