MLATC事前地図の使い方（手順）
rm /tmp/mlatc_pipe
mkfifo /tmp/mlatc_pipe
ターミナルA (プログラム実行) 通常通りビルドして実行

ターミナルB (命令送信) 別のターミナルを開き、以下のコマンドを打つ
echo t > /tmp/mlatc_pipe

パラメータ調整
別ターミナルで以下のコマンド
ros2 run rqt_reconfigure rqt_reconfigure
