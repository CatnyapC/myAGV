# myAGV 起動メモ ─ 自分のPCから操作画面を開く

## 1．自分のPCからロボットに接続する

SSH（Secure Shell）は、ネットワーク越しにロボットに安全にログインして、手元のPCからロボット上のコマンドを実行するための仕組みです。

PCをロボットと同じ研究室のネットワークに接続します。WindowsではPowerShell、Macではターミナルを開きます。WindowsでSSHが使えるかは `ssh -V` で確認できます。バージョンが表示されたら準備完了です。

```sh
ssh er@172.28.13.26
```

初回は接続先の確認が出ます。表示された鍵の指紋が研究室の機体のものと一致することを確認して `yes` を入力します。続いて、共有されたパスワードを入力して Enter を押します。入力中は画面に文字が表示されません。

## 2．設定済みの機体で起動状態を確認する

ログイン後、このターミナルで入力するコマンドはロボット上で実行されます。

```sh
pm2 status
```

`myagv-ros`、`myagv-localization`、`myagv-bridge`、`myagv-api`、`myagv-web` がすべて `online` なら、**手順5**で操作画面を開きます。設定済みでサービスが停止している場合は、手順4の「サービスの起動」に進みます。

## 3．初回セットアップで使うツール

| ツール | このプロジェクトでの役割 |
| --- | --- |
| Git | ロボットにプロジェクトのコードを取得し、最新版に更新します。 |
| uv | Web API用のPython環境を作り、必要なライブラリをそろえます。 |
| npm | Node.jsに付属するツールで、操作画面用のライブラリを入れて画面をビルドします。 |
| PM2 | ロボット側のサービスを起動し、それぞれの状態を表示します。 |

SSH先で `git --version`、`uv --version`、`node --version`、`npm --version`、`pm2 --version` を確認し、足りないものだけを入れます。

**Git と curl**

```sh
sudo apt update
sudo apt install -y git curl
```

**uv**

```sh
curl -LsSf https://astral.sh/uv/install.sh | sh
source "$HOME/.local/bin/env"
```

**Node.js と npm**（Node.js 22系では22.12以上）

研究室の機体では、Node.jsのバージョン管理にnvmを使います。新規機体では先に [nvmのインストール手順](https://github.com/nvm-sh/nvm#installing-and-updating) を実行します。

```sh
source "$HOME/.nvm/nvm.sh"
nvm install 22
nvm use 22
```

**PM2**

```sh
npm install -g pm2
```

**プロジェクトの取得**（初回、機体に `~/myAGV` がないとき）

```sh
git clone https://github.com/CatnyapC/myAGV.git ~/myAGV
```

新規機体では、公式ROS Noetic環境と `~/myagv_ros` を準備します。走行指令が途切れたときに車体が停止するよう、初回起動前にドライバとナビゲーションのパッチを適用し、ROSパッケージをビルドしてください。[実機セットアップ手順](HARDWARE_WEBUI.md#install-and-start)

## 4．更新と起動

更新・起動前に、実行中のタスクを終了し、車体が停止していることを確認します。付属の操作画面やキーボード操作プログラムを起動している場合は閉じます。

**初回のビルド・コード更新時**は、SSH先で次のコマンドを順に実行します。途中でエラーが出たら、その行で止めます。

```sh
cd ~/myAGV
git pull --ff-only
uv sync --locked --extra web
npm --prefix web ci
npm --prefix web run build
```

**サービスの起動**は、SSH先で次のコマンドを実行します。別のIPアドレスの機体を使う場合は、下の設定と手順5のURLを両方変更します。

```sh
cd ~/myAGV
pm2 startOrRestart ecosystem.robot.config.cjs
MYAGV_HARDWARE_DIR="$HOME/myAGV/web_runtime/ros" \
MYAGV_WEB_ORIGIN="http://172.28.13.26:5173" \
pm2 startOrRestart ecosystem.config.cjs --only myagv-api,myagv-web --update-env
pm2 status
```

## 5．自分のPCのブラウザで確認する

1. 自分のPCで [研究室のmyAGV操作画面](http://172.28.13.26:5173) を開きます。
2. 前方カメラとアームカメラの映像が更新されることを確認します。
3. **OPERATE → Hardware controls** を開き、ドライバとセンサーの状態を確認します。

ここまでで接続と起動の確認は完了です。
