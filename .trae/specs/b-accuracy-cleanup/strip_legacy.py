from pathlib import Path

p = Path("/home/ywj/git/Super-LIVO/solution_b_tight_coupled/super_livo_visual_b/src/pipeline/visual_pipeline.cpp")
s = p.read_text()
a = s.index("  if (estimator_options_.enable_visual) {\n    double t_prev")
b = s.index("#endif  // 旧双估计器链结束", a)
b = s.index("\n", b) + 1
s = s[:a] + s[b:]
a = s.index("#if 0  // 旧独立滤波器初始化")
b = s.index("#endif", a)
b = s.index("\n", b) + 1
s = s[:a] + s[b:]
a = s.index("#if 0  // own/LIO 双轨迹拼接已删除。")
b = s.index("#endif", a)
b = s.index("\n", b) + 1
s = s[:a] + s[b:]
p.write_text(s)
print("removed legacy blocks")
