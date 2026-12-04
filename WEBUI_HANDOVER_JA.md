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

ロボット上では、PM2が5つのサービスを管理しています。SSHでログインしたら、次のコマンドで状態を確認します。

```sh
pm2 status
```

![myAGV上のPM2が管理する5つのサービス：myagv-ros、myagv-localization、myagv-bridge、myagv-api、myagv-web](doc/diagrams/pm2-services.png)

5つとも `online` なら、手順3に進みます。起動や再起動の前に、車体とタスクが停止していることを確認し、ほかの操作プログラムを閉じてください。

- 機体の再起動後に一覧が空なら、`pm2 resurrect` で保存済みのサービス一覧を復元します。
- 一覧に `stopped` のサービスがあれば、名前を指定して再起動します。たとえば `myagv-web` なら `pm2 restart myagv-web` を実行します。

もう一度 `pm2 status` を実行し、5つとも `online` になったことを確認します。保存済みの一覧がない場合や、復元後もサービスが足りない場合は、[日本語READMEの起動手順](README.ja.md#ロボットの-webui-を起動更新する)を参照してください。

## 3．自分のPCのブラウザで確認する

1. 自分のPCで [研究室のmyAGV操作画面](http://172.28.13.26:5173) を開きます。
2. 前方カメラとアームカメラの映像が更新されることを確認します。
3. **OPERATE → Hardware controls** を開き、ドライバとセンサーの状態を確認します。

ここまでで接続と起動の確認は完了です。

## 4．コードを変更するときの開発方法

最初に、自分のGitHubアカウントでフォークを作ります（初回のみ）。

1. [myAGVのリポジトリ](https://github.com/CatnyapC/myAGV)を開き、`Fork` → `Owner` で自分を選び、`Create fork` を押します。
2. 自分のフォークで `Code` → `HTTPS` のURLをコピーします。以下のコマンドでは `FORK_URL` をそのURLに置き換えてください。[GitHub公式の手順（日本語・Windows）](https://docs.github.com/ja/pull-requests/how-tos/work-with-forks/fork-a-repo?platform=windows)

開発方法は次の2通りです。

| 方法 | 利点 | 注意点 |
| --- | --- | --- |
| 手元のPCで開発 | 機体がなくても作業できる | 実機テスト前にコードの転送が必要 |
| Remote - SSH | 実機テストが速い（PCでのコミット・プッシュも機体でのプルも不要） | 作業中は機体への接続が必要 |

### 手元のPCで開発し、myAGVで更新する

![Node.js上でViteが画面のソースコードをビルドし、WebUIの表示ファイルを作る](doc/diagrams/nodejs-intro.png)

![uvが必要なライブラリを仮想環境にインストールし、Web APIの開発環境を整える](doc/diagrams/uv-intro.png)

WebUIにはNode.js（npm付属）、Python APIの環境構築にはuvを使います。WindowsのPowerShellで必要な方をインストールします。

```powershell
winget install -e --id OpenJS.NodeJS.LTS
winget install -e --id astral-sh.uv
```

![PCでコードを編集・コミットし、自分のフォークへpush。myAGVでpullしてサービスを再起動する流れ](doc/diagrams/local-development.png)

**手元のPC**　初回は `git clone FORK_URL` で取得します。クローンしたフォルダーの `main` で編集・テストし、`FILE` を変更したファイル名に置き換えて実行します。

```powershell
git add -- FILE
git commit -m "変更内容"
git push origin main
```

**myAGV**　機体を停止し、PCから `ssh er@172.28.13.26` で接続します。WebUIとAPIを更新する例です。

```sh
cd ~/myAGV
git pull --ff-only FORK_URL main && pm2 restart myagv-web myagv-api
pm2 status
```

依存関係も変更した場合は、再起動前に[日本語READMEの更新手順](README.ja.md#ロボットの-webui-を起動更新する)に従ってください。

### VS CodeのRemote - SSHで開発する

PCのVS Codeに `Remote - SSH` 拡張機能を入れ、接続先に `er@172.28.13.26` を指定して、機体上の `~/myAGV` を開きます。編集画面はPCに表示されますが、ファイルの保存先とターミナルの実行先はどちらもmyAGVです。変更を共有するときは、機体上でコミットし、自分のGitHubアカウントで `git push FORK_URL HEAD:main` を実行します。

![PC上のVS CodeがSSH経由で機体上のVS Code Serverに接続し、ソースコードと端末を操作する仕組み](doc/diagrams/vscode-remote-ssh.png)

図と接続手順　[Microsoft「Remote Development using SSH」](https://code.visualstudio.com/docs/remote/ssh)（[CC BY 3.0 US](https://creativecommons.org/licenses/by/3.0/us/)）。
