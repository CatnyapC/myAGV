# myAGV + P340

> この日本語版は[英語版 README](README.md)の機械翻訳です。分かりにくいところがあれば、いつでも気軽にメールで聞いてください。

myAGV の車体、P340 アーム、グリッパーを操作するための WebUI です。ROS の地図とカメラ映像をリアルタイムで確認でき、手動操作、進入禁止区域の設定、自律走行、カメラを使った物品の回収（Fetch）ができます。

## ロボットの WebUI を起動・更新する

以下のコマンドはロボット上で実行します。ROS Noetic、`~/myagv_ros` ワークスペース、Python 3.11 以上、uv、Node.js、PM2 が必要です。初回は[実機のセットアップ手順](HARDWARE_WEBUI.md#install-and-start)に従い、指令が途絶えたときに車体を停止するウォッチドッグと、ナビゲーション用のパッチを適用してビルドします。パッチを更新したときは、該当するパッケージを再ビルドしてください。

更新前に、実行中のタスクを停止してください。複数のプログラムが同時に機体を制御しないよう、メーカー付属の操作画面、キーボード操作プログラム、その他のシリアル制御プログラムを終了します。

```bash
cd ~/myAGV
git pull --ff-only
uv sync --locked --extra web
npm --prefix web ci
npm --prefix web run build
pm2 startOrRestart ecosystem.robot.config.cjs
MYAGV_HARDWARE_DIR="$HOME/myAGV/web_runtime/ros" \
MYAGV_WEB_ORIGIN="http://172.28.13.26:5173" \
pm2 startOrRestart ecosystem.config.cjs --only myagv-api,myagv-web --update-env
pm2 status
```

ロボットと同じ信頼できるネットワークに PC を接続し、ブラウザで **http://172.28.13.26:5173** を開きます。別の機体を使う場合は、ブラウザの URL と `MYAGV_WEB_ORIGIN` の両方で IP アドレスを変更してください。フロントエンドはロボット上の API（ポート 8791）にリクエストを転送します。外部には公開しないでください。

サービスを起動しただけでは、アームの原点復帰や自律走行は始まりません。

## 基本操作

1. **接続を確認する。** 地図、機体の現在位置と向き、前方カメラとアームカメラの映像を確認します。**OPERATE → Hardware controls** を開き、ドライバ、センサー、コントローラの状態を確認します。
2. **地図上の現在位置を合わせる。** 保存済みの地図を使う場合は、**GOAL** に機体の実際の位置と向きを入力し、**Set pose from goal** を押します。地図上のマーカーが実機と一致したら、**Confirm map pose** を押します。リアルタイム SLAM では機体の位置と向きが自動で決まります。
3. **アームを原点復帰させる。** アームの可動範囲に人や物がないことを確認し、**Home arm** を押して確定します。**Already homed** は、今回の電源投入後に原点復帰を完了した場合だけ使います。コントローラを再起動すると原点復帰と自己位置の確認状態がリセットされるため、両方を再確認してください。
4. **手動で動かす。** **BASE**、**ARM**、**PICKUP** のいずれかを選びます。方向ボタンを押している間だけ動き、離すと停止します。PICKUP では車体を低速で動かしながらアームの位置を調整できます。グリッパーは停止中に **Open gripper** または **Close gripper** で開閉します。手動走行では進入禁止区域を自動で回避しないため、実機を見ながら操作してください。
5. **搬送姿勢を記録する。** 手動でアームを折りたたみ、車体・アーム・荷物がすべて収まる半径を実測します。測定値を入力し、測定済みのチェック欄にチェックを入れて **Record transport pose** を押します。次回から **Transport pose** を押すと、アームが記録した関節角度に戻ります。

キーボードでの操作方法は [myAGV PI マニュアル](doc/myAVG%20PI%20マニュアル.docx)を参照してください。

動作を中断するには、赤い **STOP** ボタンを押します。実機の停止ボタンにもすぐ手が届く状態で操作してください。画面の操作ボタンが無効なときは、表示された理由を確認してから続けます。

## 地図・自律走行・物品の回収

- **進入禁止区域**を設定するには、**MAP → More → No-go zone** を開き、長方形の対角にある 2 点を選んで保存します。
- **Go** は、地図上に設定した目的地まで機体を走行させます。実行には、自己位置の確認、最新のセンサーデータ、障害物と走行スペースのチェックが必要です。アームは自動で折りたたまれないため、走行前に安全な搬送姿勢にしてください。
- **Manual Item Update** は、機体を手動で撮影位置まで動かし、停止してから **MAP** で実行します。名前付きの参照物品を登録し、画像認識モデルを設定しておくと、機体を動かさずに前方カメラで撮影し、物品の位置を推定します。
- **Fetch** は、参照画像と現在の地図上の位置を登録した物品を選んで実行します。事前に画像認識モデルを設定し、把持時の高さ、アームとカメラの GOAL 姿勢、搬送時に必要な半径を記録してください。機体は物品に接近し、位置を合わせてつかみ、出発時の位置と向きに戻って物品を置きます。画面に表示される実行条件を確認してください。記録方法は [Fetch のキャリブレーション手順](HARDWARE_WEBUI.md#dual-camera-fetch-calibration)を参照してください。

## サービスの管理

```bash
# コントローラと API の直近のログを確認する
pm2 logs myagv-bridge --lines 30 --nostream
pm2 logs myagv-api --lines 30 --nostream

# Web サービスだけを再起動する
pm2 restart myagv-api myagv-web

# 操作画面で機体を停止してから、このプロジェクトのサービスを終了する
pm2 stop myagv-api myagv-web myagv-bridge myagv-localization myagv-ros
```

機体を操作できない場合は、電源、USB 接続、カメラ、ブリッジのログを確認します。TELEOP が制御権を持っている場合は、TELEOP を終了してから WebUI で操作します。再起動後の自動起動は別途設定が必要です。

## OpenRouter の API キーを設定する

[OpenRouter のアカウント](https://openrouter.ai/settings/keys)で API キーを作成します。SSH でロボットに接続し、Bash で次のコマンドを 1 行ずつ実行します。最初の行で入力を求められたらキーを貼り付けて Enter を押します。入力したキーは画面に表示されません。

```bash
read -rsp 'OpenRouter API key: ' OPENROUTER_API_KEY
printf '\n'
export OPENROUTER_API_KEY
pm2 restart myagv-api --update-env
unset OPENROUTER_API_KEY
```

**Settings → Model** で **DeepSeek V4.1 Flash** を選択します。LLM の表示が `OpenRouter · configured` になれば、バックエンドがキーを読み込んでいます。実際に利用できるかは、登録済みの物品名を入力して **Resolve** を実行すると確認できます。

PM2 はキーをメモリに保持します。キーを読み込んだ状態で `pm2 save` を実行すると、キーを含む環境変数がディスクに保存されるため、実行しないでください。
