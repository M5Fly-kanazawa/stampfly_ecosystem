# sf docs

> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

MkDocs を使用してドキュメントサイトを提供・ビルドします。

## 構文

```bash
sf docs <subcommand> [options]
```

### サブコマンド

| サブコマンド | 説明 |
|-------------|------|
| `serve` | 開発用サーバーを起動 |
| `build` | 静的サイトをビルド |

## 使用例

```bash
sf docs serve
sf docs serve --lan
sf docs build
```

> 詳細なドキュメントは今後追加予定です。
