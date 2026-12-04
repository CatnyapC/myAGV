# myAGV 起動メモ ─ 自分のPCから操作画面を開く

[![Windows PCのブラウザから研究室のLANを通じて、myAGV上のWebUI、API、ROSに接続する構成](doc/diagrams/deployment.png)](doc/diagrams/deployment.excalidraw)

## 1．自分のPCからロボットに接続する

[![WindowsのPowerShellからSSHで接続すると、同じ画面でmyAGVのLinuxコマンドを実行できる](doc/diagrams/ssh-terminals.png)](doc/diagrams/ssh-terminals.excalidraw)

SSH（Secure Shell）は、ネットワーク越しにロボットに安全にログインして、手元のPCからロボット上のコマンドを実行するための仕組みです。

PCをロボットと同じ研究室のネットワークに接続します。WindowsのPowerShellを開きます。SSHが使えるかは `ssh -V` で確認できます。バージョンが表示されたら準備完了です。

```sh
ssh er@172.28.13.26
```

初回は接続先の確認が出ます。表示された鍵の指紋が研究室の機体のものと一致することを確認して `yes` を入力します。続いて、共有されたパスワードを入力して Enter を押します。入力中は画面に文字が表示されません。

## 2．設定済みの機体で起動状態を確認する

ログイン後、このターミナルで入力するコマンドはロボット上で実行されます。

```sh
pm2 status
```

`myagv-ros`、`myagv-localization`、`myagv-bridge`、`myagv-api`、`myagv-web` がすべて `online` なら、**手順3**で操作画面を開きます。設定済みでサービスが停止している場合は、車体と実行中のタスクが停止していることを確認し、付属の操作画面やキーボード操作プログラムを閉じてから、次のコマンドでサービスを起動します。

```sh
cd ~/myAGV
pm2 startOrRestart ecosystem.robot.config.cjs
MYAGV_HARDWARE_DIR="$HOME/myAGV/web_runtime/ros" \
MYAGV_WEB_ORIGIN="http://172.28.13.26:5173" \
pm2 startOrRestart ecosystem.config.cjs --only myagv-api,myagv-web --update-env
pm2 status
```

## 3．自分のPCのブラウザで確認する

1. 自分のPCで [研究室のmyAGV操作画面](http://172.28.13.26:5173) を開きます。
2. 前方カメラとアームカメラの映像が更新されることを確認します。
3. **OPERATE → Hardware controls** を開き、ドライバとセンサーの状態を確認します。

ここまでで接続と起動の確認は完了です。

## 4．コードを変更するときの開発方法

開発方法は2通りあります。普段は手元のPCで開発し、実機のセンサーやログを見ながら調整するときは Remote - SSH が便利です。

| 方法 | 利点 | 注意点 |
| --- | --- | --- |
| 手元のPCで編集し、myAGVで更新する | 機体を使わずに開発でき、実験に使った版をコミットで共有できます。 | 実機で試すには変更をプッシュし、機体側で取り込む必要があります。 |
| VS CodeからmyAGVにSSH接続して編集する | 実機のログを見ながら、その場で修正して試せます。 | 接続中の機体を使うため、ほかの利用者と作業時間を調整します。 |

### 手元のPCで開発し、myAGVで更新する

1. 手元のPCにリポジトリをクローンし、コードを編集・テストします。WebUIの開発にはNode.jsとnpm、Python APIの開発にはuvを使います。
2. 変更をコミットし、共有リポジトリにプッシュします。
3. 機体の動作を停止してからSSHでログインします。myAGVの `~/myAGV` で同じブランチを開き、`git pull --ff-only` で変更を取り込みます。ビルドとサービスの再起動は[日本語READMEの更新手順](README.ja.md#ロボットの-webui-を起動更新する)を参照してください。

### VS CodeのRemote - SSHで開発する

PCのVS Codeに `Remote - SSH` 拡張機能を入れ、接続先に `er@172.28.13.26` を指定して、機体上の `~/myAGV` を開きます。編集画面はPCに表示されますが、ファイルの保存先とターミナルの実行先はどちらもmyAGVです。

![PC上のVS CodeがSSH経由で機体上のVS Code Serverに接続し、ソースコードと端末を操作する仕組み](doc/diagrams/vscode-remote-ssh.png)

図と接続手順　[Microsoft「Remote Development using SSH」](https://code.visualstudio.com/docs/remote/ssh)（[CC BY 3.0 US](https://creativecommons.org/licenses/by/3.0/us/)）。
