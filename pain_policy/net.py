"""The trained policies: the last few observations and the pain go into a small network (layers of 512, 256 and 128).

Every file policies/*.npz holds plain numbers: weights w0..w3, biases b0..b3, mean and std of the inputs, the size of the history."""
import numpy as np
import torch


class Net:
    def __init__(self, file):
        with np.load(file) as z:
            x = {k: torch.from_numpy(z[k]) for k in z.files}
        self.past, self.frame = (int(v) for v in x["history"])         # so many observations of this size
        self.mean, self.std, self.clip, self.guided = x["mean"], x["std"], float(x["clip"]), bool(x["guided"])
        self.layers = [(x[f"w{k}"], x[f"b{k}"]) for k in range(4)]
        self.reset()

    def reset(self):
        self.seen = None

    @torch.no_grad()
    def __call__(self, x):
        """x: this observation, then what has no history (the pain) [1, frame + n]"""
        o, more = x[:, :self.frame], x[:, self.frame:self.frame + self.mean.shape[1] - self.past * self.frame]
        self.seen = o[:, None].repeat(1, self.past, 1) if self.seen is None else torch.cat([self.seen[:, 1:], o[:, None]], 1)
        y = ((torch.cat([self.seen.reshape(1, -1), more], 1) - self.mean) / self.std).clamp(-self.clip, self.clip)
        for k, (w, b) in enumerate(self.layers):
            y = torch.nn.functional.linear(y, w, b)
            if k < 3:
                y = torch.nn.functional.elu(y)
        return y
