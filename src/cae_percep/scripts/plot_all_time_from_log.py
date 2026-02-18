#!/usr/bin/env python3
# filepath: /home/ユーザー名/Outdoor_ws/src/cae_percep/scripts/plot_all_time_from_log.py
import matplotlib.pyplot as plt
import os
import datetime
import argparse # argparseをインポート

def plot_all_time_from_log(log_file_argument):
    home_dir = os.path.expanduser("~")
    log_directory = os.path.join(home_dir, "Outdoor_ws/data/process_time")

    # 引数が絶対パスか、ファイル名のみかを確認
    if os.path.isabs(log_file_argument):
        log_file_path = log_file_argument
    else:
        # ファイル名のみの場合は、固定のディレクトリパスと結合
        log_file_path = os.path.join(log_directory, log_file_argument)

    processing_times = []

    try:
        with open(log_file_path, 'r') as f:
            next(f, None) # 最初の行を読み飛ばす (初期処理は時間がかかり，外れ値として除外されることが多い)
            for line in f:
                try:
                    processing_times.append(float(line.strip()))
                except ValueError:
                    print(f"Skipping invalid line: {line.strip()}") # この出力はC++側からは直接見えない
    except FileNotFoundError:
        print(f"Error: Log file not found at {log_file_path}")
        return
    except Exception as e:
        print(f"Error reading log file: {e}")
        return

    if not processing_times:
        print("No data to plot.")
        return

    plt.figure(figsize=(10, 6))
    plt.plot(processing_times, marker='o', linestyle='-')
    plt.title('ALL Processing Time')
    plt.xlabel('Epochs')
    plt.ylabel('Processing Time (ms)')
    plt.grid(True)
    plt.show()

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Plot ALL processing time from a specified log file.")
    # ヘルプメッセージ用に正しいログディレクトリパスを生成
    home_dir_for_help = os.path.expanduser("~")
    log_dir_for_help = os.path.join(home_dir_for_help, "Outdoor_ws/data/process_time/")
    parser.add_argument("logfile", help=f"Name of the log file (e.g., all_proc_time_YYYYMMDD_HHMMSS.log) located in '{log_dir_for_help}', or a full path to the log file.")
    args = parser.parse_args()

    plot_all_time_from_log(args.logfile) # パースした引数を関数に渡す