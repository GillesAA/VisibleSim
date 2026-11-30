import stable_baselines3, sb3_contrib, torch
from sb3_contrib import MaskablePPO
print("sb3", stable_baselines3.__version__, "| contrib", sb3_contrib.__version__, "| torch", torch.__version__)

for f in ["/home/gabdelah/Work/VisibleSim/applicationsSrc/autotest_v2/ppo_autotest_v2_agent.zip", "/home/gabdelah/Work/VisibleSim/applicationsSrc/autotest_v2/ppo_autotest_v2_agentfinetuned.zip"]:
    m = MaskablePPO.load(f, device="cpu")
    n = sum(p.numel() for p in m.policy.parameters() if p.requires_grad)
    print(f"\n=== {f} ===\nparams: {n:,}  ({n*4/1024:.1f} KB fp32)")
    print("obs:", m.observation_space)
    print("act:", m.action_space)
    print("policy_kwargs:", m.policy_kwargs)
    print(m.policy)