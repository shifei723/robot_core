最新版导航实验结果：20261208_haven_d13a1bc
算法版本：d13a1bcfd26a7fc3190d3d651220d5bbf578d860
仅包含当前 78 次正式对比与 6 次高度实验，不包含旧版本对比、排障图或历史结果目录。

先打开 index.html，或 report/navigation_atlas.pdf。
  report/figures/      10 组组合图：300 DPI PNG 和嵌入字体的矢量 PDF
  report/panels/       36 张独立子图，可用 LaTeX 按论文版心重新拼接
  report/data/         全部绘图输入；包含逐次指标与轨迹，无需原 output 目录
  statistics/         静态、动态、室内、高度四类结果 JSON
  summary.csv         最新版各方法汇总；四类任务按各自计时定义分别统计
  report/*trials.csv  78 次正式运行与 6 次高度运行的逐次记录
  paper_figure_replacement.csv  建议章节、排版、图注及对应文件；不预设最终图号
  provenance/         实验冻结配置、代码指纹与完成清单
  manifest.json / CHECKSUMS.sha256  版本、数据范围与逐文件校验

核验：python3 verify.py
重绘：python3 reproduce.py --output ../paper_figures_rebuilt
重绘依赖：numpy、matplotlib>=3.6；字体为环境依赖，Linux 思源宋体集合可自动提取 SC 字面。
Mac 导出使用宋体常规字重与 Times New Roman。PDF 已嵌入字体，可直接用于论文。
正文建议使用独立子图排版，避免缩小整张组合图后字号过小。

这是“论文结果与绘图数据包”，不是全部原始传感器数据包。
不复制 rosbag、地图数据库、完整中间日志及渲染缓存；其位置保留在来源记录中。
重新绘制全部图表不依赖原运行目录；重新执行感知或导航实验仍需工程运行环境与原始输入。
静态/动态 BARN 仅二维导航，无腿高输出；室内为运动学链路；高度专项为 MuJoCo/VINS 链路。
固定正常高度未通过与固定低高度未恢复的结果均保留。未到达者不填零到达时间。
归档不覆盖、不修改论文正文，也不自动提交或推送 Git；新实验另建版本目录。
