# FSR 原始信号频谱分析

`fsr_spectrum.py` 读取现有的 FSR 录制 CSV，为每个通道和设备时间段
分别绘制原始 ADC 信号、FFT 幅值谱、Welch 功率谱密度和 STFT 时频图。
它支持界面 **Start recording** 保存的 CSV，以及独立采集程序保存的
`samples.csv`（也支持没有 `channel` 列的单通道录制）。

## 运行

在 PowerShell 中进入 `AcousticChair2` 目录；如果还没有安装分析所需依赖，
运行：

```powershell
python -m pip install numpy scipy matplotlib
```

指定录制文件；路径包含空格时保留引号：

```powershell
python -m laptop_interface.fsr_spectrum "C:\path\to\fsr_test.csv"
```

也可以传入包含 `samples.csv` 的录制文件夹。程序默认打开图像，并在
CSV 所在目录创建一个带时间戳的结果文件夹。只保存、不弹窗时使用：

```powershell
python -m laptop_interface.fsr_spectrum "C:\path\to\fsr_test.csv" --no-show
```

常用选项：

```powershell
# 只分析通道 1，将图中频率范围限制到 2 Hz，使用 30 秒的 STFT 窗口
python -m laptop_interface.fsr_spectrum "C:\path\to\fsr_test.csv" --channel 1 --max-frequency 2 --window-seconds 30

# 使用自定义输出文件夹；窗口重叠比例设为 90%
python -m laptop_interface.fsr_spectrum "C:\path\to\fsr_test.csv" --out-dir "C:\path\to\analysis" --overlap 0.9 --no-show

# 仅分析设备重启后的指定 epoch
python -m laptop_interface.fsr_spectrum "C:\path\to\fsr_test.csv" --epoch 0
```

`--help` 可查看全部选项。`--max-frequency` 只改变图片显示范围和终端报告的
最大谱线搜索范围；FFT、Welch 和 STFT 数值文件仍保留全部可分析频率。

## 输出与解释

每个通道和 epoch 有一组结果：

- `*_analysis.png`：原始信号、FFT、Welch PSD 和 STFT。原始信号图中的
  橙色区域是用于频谱计算的数据段。
- `*_fft.csv`：单边频率和峰值幅度，单位为 Hz 和 ADC counts。
- `*_welch.csv`：单边功率谱密度，单位为 ADC counts²/Hz。
- `*_stft.npz`：`frequency_hz`、`time_s`、`amplitude_adc_peak` 数组，
  后者形状为 `(频率数, 时间窗数)`，可用 `numpy.load()` 读取。
- `*_summary.json`：采样率、可用样本数、频率间隔、分析区间及最大谱线等信息。

FFT 使用 Hann 窗并去除整段均值；Welch 和 STFT 对每个窗口去除均值。
STFT 的颜色单位是相对于 1 ADC count 峰值的 dB。较长的 STFT 窗口能改善
频率分辨率，但会降低时间分辨率；如果录制比窗口短，自动使用整段长度。
STFT 只计算完整窗口，横轴标记窗口中心。如果只有一个时间窗，就不能从
时频图判断频率怎样随时间变化，可缩短 `--window-seconds` 或录制更长时间。

采样率由各通道的设备时间戳估计，不直接假设固定采样率。无效 ADC、
序号缺失、时间倒退和较大的采样间隔会切分数据；频谱只使用最长的有效
连续段，并在线性插值到均匀时间网格后计算。图中仍显示该 epoch 的其他
有效段。异常采样间隔或大量缺失会影响频谱可靠性；可在终端输出和 JSON
中检查所用样本数、区间及时间偏差。若某一段短于 16 个有效样本，则跳过。

最高可分析频率约为采样率的一半（Nyquist 频率）。频谱峰值只是信号中的
频率成分，可能来自呼吸、运动、机械振动或噪声，不能直接当作呼吸率。
线性插值会影响高频幅值，尤其是接近 Nyquist 频率时；若关注接近采样率
一半的振动，应结合采集时钟精度和模拟抗混叠滤波条件解释结果。
