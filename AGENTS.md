## graphify

This project has a knowledge graph at graphify-out/ with god nodes, community structure, and cross-file relationships.

When the user types `/graphify`, use the installed graphify skill or instructions before doing anything else.

Rules:
- For codebase questions, first run `graphify query "<question>"` when graphify-out/graph.json exists. Use `graphify path "<A>" "<B>"` for relationships and `graphify explain "<concept>"` for focused concepts. These return a scoped subgraph, usually much smaller than GRAPH_REPORT.md or raw grep output.
- Dirty graphify-out/ files are expected after hooks or incremental updates; dirty graph files are not a reason to skip graphify. Only skip graphify if the task is about stale or incorrect graph output, or the user explicitly says not to use it.
- If graphify-out/wiki/index.md exists, use it for broad navigation instead of raw source browsing.
- Read graphify-out/GRAPH_REPORT.md only for broad architecture review or when query/path/explain do not surface enough context.
- After modifying code, run `graphify update .` to keep the graph current (AST-only, no API cost).
- This workspace includes large upstream dependency trees. Prefer exact Sirius symbols with `graphify explain` or budgeted queries (normally 800-1500 tokens) before broad traversal.

## 変更理由と引き継ぎ

Codex、DeepSeek（OpenCode）、その他の作業者は、コード・設定・地図などを追加、変更、削除したら、作業完了または引き継ぎ前にルートの [CHANGE_NOTES.md](CHANGE_NOTES.md) に追記する。内容が同じ目的の変更は1件にまとめる。

- 作業した側のファイルに追記する。同期する場合は、変更と対応する記録を一緒に取り込む。
- 対象はリポジトリルートからの正確な相対パス。1ファイルにつき1行書く。サブモジュール内も親リポジトリからのパスを使う。リネームでは旧パスと新パスを記録する。
- 理由には「何に困って、何を成立させるために変えたか」を1〜2文で書く。確認欄には実施した確認と未確認の範囲を書く。
- 記録は末尾に追記する。比較ページは対象パスと完全一致する直近3件を、PC・NUCそれぞれの作業ツリーから表示する。

書式は以下にそろえる。

```markdown
## YYYY-MM-DD | 変更の短い見出し
- 対象: `relative/path/to/file`
- 対象: `relative/path/to/another-file`
- 理由: 変更が必要になった背景と、実現したい動作。
- 確認: 実行した確認、または未確認の範囲。
```
