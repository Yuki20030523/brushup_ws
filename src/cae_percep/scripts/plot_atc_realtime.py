#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from collections import deque # 固定長のキューを使用するとメモリ効率が良い場合がある

# データを保持するリスト (例: 最新200件を表示)
# deque はスレッドセーフではないので、ROSコールバックとアニメーション更新が
# 異なるスレッドで実行される場合は注意が必要ですが、ここでは同一スレッドを想定。
processing_times_data = deque(maxlen=200)

class TimePlotterNode(Node):
    def __init__(self):
        super().__init__('atc_time_plotter_node')
        self.subscription = self.create_subscription(
            Float64,
            'atc_processing_time',  # C++側でパブリッシュするトピック名
            self.time_callback,
            10) # QoSプロファイル
        self.get_logger().info('ATC Time Plotter Node has been started and is subscribing to "atc_processing_time".')

    def time_callback(self, msg):
        """トピックからメッセージを受信したときのコールバック関数"""
        global processing_times_data
        processing_times_data.append(msg.data)
        # self.get_logger().info(f'Received time: {msg.data:.2f} ms') # デバッグ用

# グラフのFigureとAxesを準備
fig, ax = plt.subplots(figsize=(10, 6))

def update_graph(frame):
    """グラフを更新する関数 (FuncAnimationから呼び出される)"""
    global processing_times_data
    if processing_times_data: # データがあればプロット
        ax.clear()  # 前の描画をクリア
        ax.plot(list(processing_times_data), marker="o", linestyle="-", color="r", label="ATC Processing Time")
        ax.set_title("ATC Processing Time (Real-time via ROS Topic)")
        ax.set_xlabel(f"Sample Count (Last {processing_times_data.maxlen} samples)")
        ax.set_ylabel("Processing Time (ms)")
        ax.legend(loc='upper left')
        ax.grid(True)

def main(args=None):
    rclpy.init(args=args)
    plotter_node = TimePlotterNode()

    # FuncAnimationのコールバック内でROSのイベントを処理する
    def animate_and_spin(frame):
        try:
            # タイムアウトを非常に短く設定して、ほぼノンブロッキングにする
            # これにより、GUIの応答性を保ちつつROSメッセージを処理
            rclpy.spin_once(plotter_node, timeout_sec=0.001)
        except Exception as e:
            plotter_node.get_logger().error(f"Error during spin_once: {e}")
        update_graph(frame) # グラフ更新関数を呼び出す

    # アニメーションを設定 (例: 500ms = 0.5秒ごとに更新)
    ani = animation.FuncAnimation(fig, animate_and_spin, interval=500, cache_frame_data=False)

    try:
        plt.show()  # グラフウィンドウを表示 (これはブロッキング呼び出し)
    except KeyboardInterrupt:
        plotter_node.get_logger().info('Plotting stopped by user (KeyboardInterrupt).')
    finally:
        # ノードのクリーンアップ
        plotter_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()