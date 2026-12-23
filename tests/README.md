# 自動化測試

在專案根目錄執行 MATLAB 測試，涵蓋輪胎、車體、平衡點、閉迴路評分、四種控制器與感測延遲。部分測試需要 Simulink 或 Symbolic Math Toolbox。首次執行時，若無 Exp 2 輸出目錄，測試會呼叫 `run_exp02` 建立 Simulink 所需的參考軌跡。若已有目錄但缺少軌跡，請先備份該目錄，再執行 `run_exp02`。

```matlab
addpath(genpath(pwd))
out = runtests('tests');
disp(table(out))
assert(all([out.Passed]))
```

Python 的 PPO 測試需有 PyTorch。在根目錄執行 `PYTHONPATH=. python3 tests/test_ppo_truncation_bootstrap.py`。
