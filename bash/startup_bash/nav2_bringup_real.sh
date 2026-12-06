#!/bin/bash
trap 'echo ""; echo "Ctrl + Cが押されましたが、ウィンドウは閉じません"' 2
cd ~/sirius_jazzy_ws

MAPS_DIR="${HOME}/sirius_jazzy_ws/maps_waypoints/maps"
LANDMARKS_DIR="${HOME}/sirius_jazzy_ws/maps_waypoints/landmarks"
CURRENT_MAP_STATE="${HOME}/.sirius_nav2_current_map.yaml"

read_previous_map() {
    python3 - "$CURRENT_MAP_STATE" <<'PY'
import sys
import yaml

try:
    with open(sys.argv[1], encoding="utf-8") as file:
        state = yaml.safe_load(file)
except (OSError, ValueError, yaml.YAMLError):
    sys.exit(0)
if isinstance(state, dict) and isinstance(state.get("current_map"), str):
    print(state["current_map"])
PY
}

# 地図を選択
select_map() {
    local -a maps
    local previous map_name selection i previous_choice=0
    previous=$(read_previous_map)
    echo "========================================="
    echo "  利用可能な地図一覧"
    echo "========================================="
    
    mapfile -d '' -t maps < <(find "$MAPS_DIR" -name "*.yaml" -type f -print0 | sort -z)
    
    if [ ${#maps[@]} -eq 0 ]; then
        echo "エラー: $MAPS_DIR に地図ファイルが見つかりません"
        return 1
    fi
    
    for i in "${!maps[@]}"; do
        map_name=${maps[$i]#"$MAPS_DIR"/}
        map_name=${map_name%.yaml}
        if [[ "${maps[$i]}" == "$previous" ]]; then
            previous_choice=$((i+1))
        fi
        if [[ "${maps[$i]}" != "$previous" ]]; then
            printf '  [%d] %s\n' "$((i+1))" "$map_name"
        elif [[ -t 1 && ${TERM:-} != dumb && ! -v NO_COLOR ]]; then
            printf '  \033[1;36m[%d] %s  前回\033[0m\n' "$((i+1))" "$map_name"
        else
            printf '  [%d] %s  前回\n' "$((i+1))" "$map_name"
        fi
    done
    
    echo "========================================="
    echo -n "番号を入力してください (0: 前回、1-${#maps[@]}: 一覧): "
    IFS= read -r selection || return 2
    if [[ "$selection" == 0 ]]; then
        if (( previous_choice == 0 )) || [[ ! -f "$previous" ]]; then
            echo "前回の地図が見つかりません。一覧から選んでください。"
            return 1
        fi
        selection=$previous_choice
    fi
    
    if [[ ! "$selection" =~ ^[0-9]+$ ]] || [ "$selection" -lt 1 ] || [ "$selection" -gt ${#maps[@]} ]; then
        echo "エラー: 無効な選択です"
        return 1
    fi
    
    selected_map="${maps[$((10#$selection-1))]}"
    echo "選択された地図: $(basename "$selected_map" .yaml)"
    echo ""
}

write_current_map_state() {
    local map_path="$1"
    python3 - "$map_path" "$LANDMARKS_DIR" "$CURRENT_MAP_STATE" <<'PY'
import os
import sys
import yaml

map_path, landmarks_dir, state_path = sys.argv[1:4]
map_yaml = os.path.basename(map_path)
map_name = os.path.splitext(map_yaml)[0]
matched_landmark = ""

if os.path.isdir(landmarks_dir):
    for filename in sorted(os.listdir(landmarks_dir)):
        if not filename.endswith((".yaml", ".yml")):
            continue
        path = os.path.join(landmarks_dir, filename)
        try:
            with open(path, "r") as f:
                data = yaml.safe_load(f) or {}
        except Exception:
            continue
        map_info = data.get("map", {})
        candidates = {
            str(map_info.get("yaml", "")),
            str(map_info.get("name", "")),
            os.path.basename(str(map_info.get("path", ""))),
        }
        if map_yaml in candidates or map_name in candidates:
            matched_landmark = path
            break

state = {
    "current_map": map_path,
    "current_map_name": map_name,
    "current_map_yaml": map_yaml,
    "current_landmarks": matched_landmark,
}
with open(state_path, "w") as f:
    yaml.safe_dump(state, f, allow_unicode=True, sort_keys=False)

if matched_landmark:
    print(f"対応ランドマーク: {os.path.basename(matched_landmark)}")
else:
    print("対応ランドマーク: 未設定")
PY
}

while : ;do
    read -r -p "Press [Enter] key to start nav2 bringup..." || exit 0
    source install/setup.bash
    
    selected_map=""
    select_map
    selection_status=$?
    
    if [ "$selection_status" -eq 2 ]; then
        exit 0
    fi
    if [ "$selection_status" -ne 0 ] || [ -z "$selected_map" ]; then
        echo "地図の選択がキャンセルされました"
        continue
    fi

    write_current_map_state "$selected_map"
    
    # Prompt for semantic costmap layer (default OFF)
    read -r -p "セマンティックコストレイヤー(semantic_layer)を有効にしますか？ (y/N): " use_semantic || exit 0
    use_semantic=$(echo "$use_semantic" | tr '[:upper:]' '[:lower:]')
    
    PARAMS_FILE="${HOME}/sirius_jazzy_ws/params/nav2_params.yaml"
    if [ "$use_semantic" = "y" ] || [ "$use_semantic" = "yes" ]; then
        PARAMS_FILE="${HOME}/sirius_jazzy_ws/params/nav2_params_semantic.yaml"
        echo "セマンティックレイヤーを有効にして起動します。"
    else
        echo "セマンティックレイヤーを無効にして起動します。"
    fi
    
    ros2 launch sirius_navigation nav2_mux.launch.py \
    use_sim_time:=False \
    wait_for_localization:=True \
    map:="$selected_map" \
    params_file:="$PARAMS_FILE" \
    use_composition:=False
done
