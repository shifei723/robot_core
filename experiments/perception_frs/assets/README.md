本目录存放按当前主机架构编译的 FRS evaluator 与可选字体，不纳入 Git。
通过 bash ../run.sh build 生成计算器；字体优先复制最新已归档实验 fonts/。
无字体文件时由 matplotlib 系统字体回退，输出可能提示缺失字形。
