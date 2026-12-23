import os

def simplify_joint_data(input_path, output_path):
    """
    读取 input_path 中的关节角度数据，按以下规则精简：
    - 从第一帧开始保留；
    - 对于后续每一帧，若其六个关节角度与上一个保留帧的对应角度差值绝对值均小于 0.5，
      则丢弃该帧；否则保留该帧，并作为新的比较基准；
    - 无论是否满足条件，最后一帧始终保留。
    输出文件使用逗号分隔各关节数据。
    """
    with open(input_path, 'r', encoding='utf-8') as f:
        lines = f.readlines()

    if not lines:
        return

    # 第一行视为表头，原样保留
    header = lines[0].rstrip('\n')
    data_lines = lines[1:]

    frames = []
    for line in data_lines:
        stripped = line.strip()
        if not stripped:
            continue

        # 自动检测分隔符：优先逗号，其次空白
        if ',' in stripped:
            parts = [p.strip() for p in stripped.split(',')]
        else:
            parts = stripped.split()

        if len(parts) != 6:
            continue  # 跳过列数不对的行

        try:
            values = [float(x) for x in parts]
        except ValueError:
            continue

        frames.append((parts, values))  # 保存原始字符串列表和数值列表

    if not frames:
        with open(output_path, 'w', encoding='utf-8') as f:
            f.write(header + '\n')
        return

    kept = [frames[0]]  # 第一帧总是保留

    for i in range(1, len(frames)):
        parts, values = frames[i]
        last_kept_values = kept[-1][1]
        # 检查所有关节的差值是否都小于 0.5
        if all(abs(values[j] - last_kept_values[j]) < 0.5 for j in range(6)):
            continue  # 丢弃该帧
        else:
            kept.append((parts, values))

    # 确保最后一帧被保留
    last_frame = frames[-1]
    if kept[-1] != last_frame:
        kept.append(last_frame)

    # 写入输出文件，数据行用逗号连接
    with open(output_path, 'w', encoding='utf-8') as f:
        f.write(header + '\n')
        for parts, _ in kept:
            f.write(','.join(parts) + '\n')


if __name__ == '__main__':
    # 请根据实际情况修改输入和输出文件路径
    input_file = 'C:\\Users\\Yu Zilu\\Desktop\\ManipulatorUI\\trajectory\\5. 抓小车收回.txt'      # 原始数据文件
    output_file = 'C:\\Users\\Yu Zilu\\Desktop\\ManipulatorUI\\trajectory\\5. 抓小车收回_精简.txt'  # 精简后保存的文件
    simplify_joint_data(input_file, output_file)
    print(f"处理完成，结果已保存至 {output_file}")