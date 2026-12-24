"""Optional CPU training for the MuJoCo demonstration and residual policy."""

import numpy as np
import torch
from torch import nn

from .cutting.guided import HOVER
from .scene import TABLE


def network(inputs, outputs):
    return nn.Sequential(
        nn.Linear(inputs, 16), nn.Tanh(), nn.Linear(16, 16), nn.Tanh(), nn.Linear(16, outputs)
    ).double()


def export(net):
    return [
        [layer.weight.detach().tolist(), layer.bias.detach().tolist()]
        for layer in net
        if isinstance(layer, nn.Linear)
    ]


def regress(features, targets, train, *, bounded):
    x = torch.as_tensor(features, dtype=torch.float64)
    y = torch.as_tensor(targets, dtype=torch.float64).reshape(-1, 1)
    net = network(x.shape[1], 1)
    opt = torch.optim.LBFGS(
        net.parameters(),
        line_search_fn="strong_wolfe",
        max_iter=350,
        tolerance_change=1e-14,
        tolerance_grad=1e-10,
    )

    def predict(a):
        out = net(a)
        return out.clamp(0, 1) if bounded else out

    def closure():
        opt.zero_grad()
        loss = (predict(x[train]) - y[train]).square().mean()
        loss.backward()
        return loss

    # Start inside the unsaturated range for the clipped transverse actuator.
    if bounded:
        with torch.no_grad():
            net[-1].bias.fill_(0.5)
    opt.step(closure)
    with torch.no_grad():
        err = (predict(x[~train]) - y[~train]).abs()
    return export(net), float(err.mean()), float(err.max())


def imitate(path, seed=28):
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    with np.load(path, allow_pickle=False) as d:
        cuts, phases, z, feed = (d[k] for k in ("cut", "phase", "command_m", "feed"))
    examples = []
    bottom = TABLE + 0.00015
    for k in range(9):
        for phase in ("CUT_DOWN", "CUT_UP"):
            cmd = z[(cuts == k) & (phases == phase)]
            if phase == "CUT_DOWN":
                cmd = cmd[: np.flatnonzero(np.abs(cmd - bottom) < 1e-8)[0] + 1]
                progress = (HOVER - cmd) / (HOVER - bottom)
            else:
                progress = (cmd - bottom) / (HOVER - bottom)
            examples.extend((k, 2 * i / len(cmd) - 1, v) for i, v in enumerate(progress, 1))
            examples.append((k, -1, 0))
    rows = np.array(examples)
    curve, mae, peak = regress(rows[:, 1:2], rows[:, 2], rows[:, 0] < 6, bounded=False)
    horizontal, dy, dy_peak = regress(feed[:, 2:4] * 1e4, feed[:, 4] * 1e4, feed[:, 0] < 6, bounded=True)
    return {"curve_net": curve, "feed_net": horizontal}, {
        "z_mae_mm": mae * (HOVER - bottom) * 1000,
        "z_max_mm": peak * (HOVER - bottom) * 1000,
        "dy_mae_mm": dy * 0.1,
        "dy_max_mm": dy_peak * 0.1,
        "train_feed": int(sum(feed[:, 0] < 6)),
        "held_out_feed": int(sum(feed[:, 0] >= 6)),
    }


class PPO:
    """Clipped actor and learned value baseline at coordinated motion decisions."""

    def __init__(self, seed=28, *, inputs=8, actions=5):
        torch.set_num_threads(1)
        torch.manual_seed(seed)
        self.actor = network(inputs, actions)
        self.critic = network(inputs, 1)
        self.opt = torch.optim.Adam(
            [
                {"params": self.actor.parameters(), "lr": 0.006},
                {"params": self.critic.parameters(), "lr": 0.012},
            ]
        )
        nn.init.zeros_(self.actor[-1].weight)
        nn.init.zeros_(self.actor[-1].bias)

    def update(self, episodes, epochs=10):
        rows = [row for ep in episodes for row in ep["steps"]]
        states = torch.tensor([r["obs"] for r in rows], dtype=torch.float64)
        actions = torch.tensor([r["action"] for r in rows])
        old = torch.tensor([r["logp"] for r in rows], dtype=torch.float64)
        with torch.no_grad():
            values = self.critic(states).flatten()
            adv = torch.zeros_like(values)
            offset = 0
            for ep in episodes:
                last = gae = 0.0
                for i in reversed(range(len(ep["steps"]))):
                    j = offset + i
                    delta = ep["steps"][i]["reward"] + 0.99 * last - values[j]
                    gae = delta + 0.99 * 0.95 * gae
                    adv[j] = gae
                    last = values[j]
                offset += len(ep["steps"])
            returns = adv + values
            adv = (adv - adv.mean()) / (adv.std(unbiased=False) + 1e-8)
        for _ in range(epochs):
            dist = torch.distributions.Categorical(logits=self.actor(states))
            ratio = (dist.log_prob(actions) - old).exp()
            surrogate = torch.minimum(adv * ratio, adv * ratio.clamp(0.8, 1.2))
            loss = (
                -surrogate.mean()
                + 0.5 * (self.critic(states).flatten() - returns).square().mean()
                - 0.01 * dist.entropy().mean()
            )
            self.opt.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(self.actor.parameters(), 0.5)
            nn.utils.clip_grad_norm_(self.critic.parameters(), 0.5)
            self.opt.step()
        return {
            "samples": len(rows),
            "value_loss": float((values - returns).square().mean()),
            "clip_fraction": float(((ratio - 1).abs() > 0.2).double().mean()),
        }
