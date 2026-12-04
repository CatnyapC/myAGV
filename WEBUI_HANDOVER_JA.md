# myAGV 起動メモ ─ 自分のPCから操作画面を開く

[![Windows PCのブラウザから研究室のLANを通じて、myAGV上のWebUI、API、ROSに接続する構成](doc/diagrams/deployment.png)](doc/diagrams/deployment.excalidraw)

## 1．Windows PCに開発ツールを入れる（初回のみ）

SSHで接続する前に、自分のWindows PCでPowerShellを開きます。手元でコードを取得・編集するために、次のコマンドを1行ずつ実行します。

| ツール | 用途 | PowerShellでのインストール |
| --- | --- | --- |
| Git | プロジェクトのコードを自分のPCに取得し、変更履歴を管理します。 | `winget install -e --id Git.Git` |
| uv | Web APIの開発に使うPython環境とライブラリをそろえます。 | `winget install -e --id astral-sh.uv` |
| Node.js と npm | 操作画面の開発に使います。Node.jsに付属するnpmでライブラリを入れ、画面をビルドします。 | `winget install -e --id OpenJS.NodeJS.LTS` |
| PM2（ローカル開発用・任意） | Windows上のプロセスを管理します。Node.jsを入れた後、PowerShellを開き直して実行します。 | `npm.cmd install -g pm2` |

インストール後、PowerShellを開き直し、`git --version`、`uv --version`、`node --version`、`npm.cmd --version` で確認します。

プロジェクトを初めて取得するときは、Windows側の作業フォルダーで次のコマンドを実行します。

```powershell
git clone https://github.com/CatnyapC/myAGV.git
```

## 2．自分のPCからロボットに接続する

[![WindowsのPowerShellからSSHで接続すると、同じ画面でmyAGVのLinuxコマンドを実行できる](doc/diagrams/ssh-terminals.png)](doc/diagrams/ssh-terminals.excalidraw)

SSH（Secure Shell）は、ネットワーク越しにロボットに安全にログインして、手元のPCからロボット上のコマンドを実行するための仕組みです。

PCをロボットと同じ研究室のネットワークに接続します。WindowsのPowerShellを開きます。SSHが使えるかは `ssh -V` で確認できます。バージョンが表示されたら準備完了です。

```sh
ssh er@172.28.13.26
```

初回は接続先の確認が出ます。表示された鍵の指紋が研究室の機体のものと一致することを確認して `yes` を入力します。続いて、共有されたパスワードを入力して Enter を押します。入力中は画面に文字が表示されません。

## 3．設定済みの機体で起動状態を確認する

ログイン後、このターミナルで入力するコマンドはロボット上で実行されます。ここでの `pm2 status` は、ロボット側のPM2が管理しているサービスを表示します。

```sh
pm2 status
```

`myagv-ros`、`myagv-localization`、`myagv-bridge`、`myagv-api`、`myagv-web` がすべて `online` なら、**手順4**で操作画面を開きます。設定済みでサービスが停止している場合は、車体と実行中のタスクが停止していることを確認し、付属の操作画面やキーボード操作プログラムを閉じてから、次のコマンドでサービスを起動します。

```sh
cd ~/myAGV
pm2 startOrRestart ecosystem.robot.config.cjs
MYAGV_HARDWARE_DIR="$HOME/myAGV/web_runtime/ros" \
MYAGV_WEB_ORIGIN="http://172.28.13.26:5173" \
pm2 startOrRestart ecosystem.config.cjs --only myagv-api,myagv-web --update-env
pm2 status
```

## 4．自分のPCのブラウザで確認する

1. 自分のPCで [研究室のmyAGV操作画面](http://172.28.13.26:5173) を開きます。
2. 前方カメラとアームカメラの映像が更新されることを確認します。
3. **OPERATE → Hardware controls** を開き、ドライバとセンサーの状態を確認します。

ここまでで接続と起動の確認は完了です。
