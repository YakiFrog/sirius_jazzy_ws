# 変更理由・引き継ぎ

ルートの [AGENTS.md](AGENTS.md) の書式に沿って、末尾に追記します。

## 2026-12-05 | MPPIとNav2復旧の自動読み上げ
- 対象: `other_programs/sirius_launcher/automatic_speech.py`
- 対象: `other_programs/sirius_launcher/navigation_speech.py`
- 対象: `other_programs/sirius_launcher/static/navigation_diagnostics.js`
- 理由: 障害物での停止、大きな回避、復旧の後退を操作者が見分けられるように、Launcherの走行診断から発話条件・セリフ・表情を調整できるようにした。
- 確認: 停止と後退は既存BAG、回避は模擬入力で判定を確認。PC・NUCの設定画面を確認。実機走行中の自動発話は未確認。

## 2026-12-06 | 変更理由の記録ルール
- 対象: `AGENTS.md`
- 対象: `CHANGE_NOTES.md`
- 理由: PCとNUCの差分から同期先を決めるとき、行の差だけでは変更の意図が分からないため。CodexとDeepSeekが同じ書式で理由と確認結果を共有する。
- 確認: PC・NUCで同じ書式を採用。比較ページはファイルの相対パスから記録を参照する。

## 2026-12-06 | 稼働中とTerminalのジャンル表示・選択一括操作
- 対象: `other_programs/sirius_launcher/launcher.html`
- 対象: `other_programs/sirius_launcher/static/console.js`
- 対象: `other_programs/sirius_launcher/static/program_groups.css`
- 対象: `other_programs/sirius_launcher/static/program_groups.js`
- 対象: `other_programs/sirius_launcher/static/terminal.js`
- 対象: `other_programs/sirius_launcher/tests/test_web_restart_all.py`
- 対象: `other_programs/sirius_launcher/web_server.py`
- 理由: 稼働中とTerminalに同じジャンル見出しを設け、選んだプログラムを確認してまとめて停止・再起動できるようにした。確認時と実行時でプロセスが変わった対象は操作を見送る。
- 確認: pytest 15件・Node 12件が通過。模擬プロセスを使ったブラウザーで、個別・ジャンル選択、更新中の選択保持、確認とキャンセル、一括操作、Terminal、スマホ幅を確認。NUCのTailscale経由ブラウザーでジャンル表示、選択確認とキャンセルを確認。Webサーバー再起動前後の16件は同じPIDで稼働。実機の停止・再起動操作は未実施。

## 2026-12-06 | 起動メニューの前回選択を表示
- 対象: `bash/startup_bash/nav2_bringup_real.sh`
- 対象: `bash/startup_bash/move_goal.sh`
- 理由: 地図やウェイポイント一覧から前回使ったファイルを見つけやすくする。地図は既存の状態ファイルを読み、ウェイポイントは最後のパスを1件保存して、次回の起動メニューで強調する。
- 確認: Bash構文と模擬ROSコマンドで、再起動時の強調、疑似端末の色、空白のある階層と同名ファイルの選択、デフォルトのウェイポイントを確認。

## 2026-12-06 | 起動メニューの0で前回を選択
- 対象: `bash/startup_bash/nav2_bringup_real.sh`
- 対象: `bash/startup_bash/move_goal.sh`
- 理由: 起動時に番号を探さず、前回の地図またはウェイポイントを再選択できるようにした。保存先が現在の一覧に存在する場合だけ0を受理する。
- 確認: Bash構文と模擬ROSコマンドで、0での再選択、履歴なし・ファイル削除時の拒否、mv_goalの空欄時のデフォルトを確認。

## 2026-12-06 | nav2_realとmv_goalのターミナルモニター試験
- 対象: `other_programs/sirius_launcher/launcher.html`
- 対象: `other_programs/sirius_launcher/static/terminal.css`
- 対象: `other_programs/sirius_launcher/static/terminal.js`
- 対象: `other_programs/sirius_launcher/static/terminal_monitor.js`
- 対象: `other_programs/sirius_launcher/tests/test_terminal_monitor.cjs`
- 理由: ログが流れても地図・WP・進捗を見られるようにし、エラーとINFOを分ける。Launcherのペインでモニターを選んだときだけ表示し、入力待ちは生ログで受け付ける。
- 確認: Nodeテスト10件が通過。模擬ログを使ったブラウザーで、地図、WP・距離・アクション・進捗、ペイン幅への追従、生ログへの切り替えを確認。NUCでは地図名、表示切り替え、mv_goalの入力待ちで生ログに戻ることを確認。実走行中のWP更新は未確認。

## 2026-12-06 | Terminalのコンパクト表示とNav2ログの整理
- 対象: `other_programs/sirius_launcher/launcher.html`
- 対象: `other_programs/sirius_launcher/static/terminal.css`
- 対象: `other_programs/sirius_launcher/static/terminal.js`
- 対象: `other_programs/sirius_launcher/static/terminal_monitor.js`
- 対象: `other_programs/sirius_launcher/static/teleop.js`
- 対象: `other_programs/sirius_launcher/tests/test_terminal_monitor.cjs`
- 理由: 警告が連続してもINFOを読めるように双方のスクロール枠を確保し、30秒以内に繰り返す警告は件数で表示する。タブと分割操作を1行に収め、プログラム一覧とテレオペを必要なときに開けるようにする。
- 確認: Nodeテスト11件、模擬ログを使った幅390〜1700pxのブラウザーで、警告の集約・詳細展開、縦横分割、WP表示、入力待ちの生ログ切替、テレオペの開閉を確認。NUCの稼働中のLauncherで配信とTerminalの表示を確認。実機走行は未実施。

## 2026-12-06 | NUCのmv_goalモニターに一時停止・再開・指定WPを反映
- 対象: `other_programs/sirius_launcher/launcher.html`
- 対象: `other_programs/sirius_launcher/navigation_control.py`
- 対象: `other_programs/sirius_launcher/web_server.py`
- 対象: `other_programs/sirius_launcher/static/terminal.css`
- 対象: `other_programs/sirius_launcher/static/terminal_monitor.js`
- 対象: `src/sirius/sirius_interfaces/CMakeLists.txt`
- 対象: `src/sirius/sirius_interfaces/srv/WaypointRouteControl.srv`
- 対象: `src/sirius/sirius_navigation/package.xml`
- 対象: `src/sirius/sirius_navigation/sirius_navigation/move_goal.py`
- 対象: `src/sirius/sirius_navigation/test/test_move_goal_normal_arrival.py`
- 理由: PC版の操作機能をNUCに同期した。NUCのゴール結果処理と再送周期を保持し、ゴール切替と既存の結果処理で同じNav2結果を監視する。
- 確認: NUCでROSインターフェースとナビゲーションをビルドし、Pythonテスト45件に合格。隔離したROSドメインで一時停止、古いルート指定の拒否、WP27からWP10への切替、再開を確認。LauncherのWebサーバー再起動前後で管理中16プロセスのPIDが一致し、NUCのブラウザーで新しいボタンの読み込みを確認。実機へ走行指令は送信していない。

## 2026-12-06 | NUC版LauncherWebの字幕をPCでは顔の下、スマホでは下中央に表示
- 対象: `other_programs/sirius_launcher/launcher.html`
- 対象: `other_programs/sirius_launcher/face_bridge.py`
- 対象: `other_programs/sirius_launcher/static/operations_home.js`
- 対象: `other_programs/sirius_launcher/static/face.css`
- 対象: `other_programs/sirius_launcher/tests/test_face_bridge.py`
- 理由: 閲覧幅に応じて字幕を重ね、表示中にヘッダーや本文の位置が動かないようにした。SiriusFaceのrendererから表示中の字幕を連携し、Face AppImageを更新した。本文を押し下げる従来の字幕帯はLauncher画面から外した。
- 確認: NUCのFace関連テスト33件が通過。NUCのLauncherをブラウザーで開き、PC幅とスマホ幅で実際のSiriusFace字幕の位置、レイアウト維持、表示の終了を確認。Launcher管理中の16プロセスのPIDは再起動前後で一致。差し替え前のファイルはホームのsirius_trials下の今回のバックアップに保存。

## 2026-12-06 | 3Dの既定レイアウトを走行確認（軽量）に変更
- 対象: `other_programs/sirius_launcher/sirius_visualization_layout.json`
- 対象: `other_programs/sirius_launcher/static/visualization.js`
- 対象: `other_programs/sirius_launcher/launcher.html`
- 理由: 添付の走行確認（軽量）レイアウトを標準にした。標準を選択済みのブラウザーにも一度読み込ませ、個別に選んだ保存済みレイアウトは保持する。
- 確認: 配信中の標準レイアウトが添付JSONと一致し、ブラウザーが3Dビューへ新しい標準レイアウトを渡すことを確認。Launcherと走行プログラムを再起動せず反映した。
