"""Vídeo lado a lado: quadro do MuJoCo (esquerda) + gráficos de três painéis se desenhando
em sincronia (direita). Para o bloco V2 do vídeo de apresentação."""
import imageio.v2 as imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cinematica.ur5e import QD_MAX


def video_lado_a_lado(log, caminho, titulo, fps=30):
    quadros = log["quadros"]
    if not quadros:
        raise ValueError("log sem quadros: rode simular(..., fps_video=30, renderizador=...)")
    h, w_img = quadros[0].shape[:2]
    t = log["t"]
    dpi = 100
    fig, ax = plt.subplots(3, 1, figsize=(w_img / dpi * 1.1, h / dpi), dpi=dpi, sharex=True)
    fig.subplots_adjust(left=0.13, right=0.86, top=0.9, bottom=0.1, hspace=0.35)
    fig.suptitle(titulo, fontsize=9)
    # ① juntas
    lq = [ax[0].plot([], [], lw=1.2, label=f"q̇{i+1}")[0] for i in range(6)]
    ax[0].axhline(np.degrees(QD_MAX[0]), color="k", ls="--", lw=0.7)
    ax[0].axhline(-np.degrees(QD_MAX[0]), color="k", ls="--", lw=0.7)
    qd = np.degrees(log["qd"])
    lim = max(30, min(200, 1.15 * np.abs(qd).max()))
    ax[0].set(ylim=(-lim, lim), ylabel="q̇ [°/s]")
    ax[0].set_title("① juntas (medido)", fontsize=8, loc="left")
    ax[0].legend(fontsize=5.5, ncol=6, loc="lower left")
    # ② efetuador
    vd = np.linalg.norm(log["v_d"], axis=1)
    vm = np.linalg.norm(log["v"], axis=1)
    e = 1e3 * log["e_pos"]
    lvd, = ax[1].plot([], [], "k--", lw=1, label="‖v‖ desejada")
    lvm, = ax[1].plot([], [], "C0", lw=1.5, label="‖v‖ medida")
    ax[1].set(ylim=(0, 1.2 * max(vd.max(), vm.max(), 1e-3)), ylabel="‖v‖ [m/s]")
    b1 = ax[1].twinx()
    le, = b1.plot([], [], "C3", lw=1.2, label="‖e‖ [mm]")
    b1.set_ylim(0, 1.15 * max(e.max(), 0.1)); b1.set_ylabel("‖e‖ [mm]", color="C3", fontsize=7)
    ax[1].set_title("② efetuador", fontsize=8, loc="left")
    ax[1].legend(handles=[lvd, lvm, le], fontsize=5.5, loc="upper left")
    # ③ manipulabilidade
    lw_, = ax[2].plot([], [], "C2", lw=1.5, label="w")
    ax[2].set(ylim=(0, 1.15 * log["w"].max()), ylabel="w", xlabel="tempo [s]", xlim=(t[0], t[-1]))
    b2 = ax[2].twinx()
    ls_, = b2.plot([], [], "C1", lw=1.2, label="σ_min")
    b2.set_ylim(0, 1.15 * log["sigma_min"].max()); b2.set_ylabel("σ_min", color="C1", fontsize=7)
    ax[2].set_title("③ manipulabilidade", fontsize=8, loc="left")
    ax[2].legend(handles=[lw_, ls_], fontsize=5.5, loc="upper left")
    cursores = [a.axvline(0, color="m", lw=0.8) for a in ax]
    for a in list(ax) + [b1, b2]:
        a.tick_params(labelsize=6)
        a.yaxis.label.set_size(7)
    for a in ax:
        a.grid(alpha=0.3)

    escritor = imageio.get_writer(caminho, fps=fps, codec="libx264", quality=7, macro_block_size=8)
    for k, img in enumerate(quadros):
        tk = k / fps
        n = int(np.searchsorted(t, tk, side="right"))
        for i in range(6):
            lq[i].set_data(t[:n], qd[:n, i])
        lvd.set_data(t[:n], vd[:n]); lvm.set_data(t[:n], vm[:n]); le.set_data(t[:n], e[:n])
        lw_.set_data(t[:n], log["w"][:n]); ls_.set_data(t[:n], log["sigma_min"][:n])
        for c in cursores:
            c.set_xdata([tk, tk])
        fig.canvas.draw()
        graf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
        gh = min(graf.shape[0], h)
        painel = np.full((h, graf.shape[1], 3), 255, np.uint8)
        painel[:gh] = graf[:gh]
        escritor.append_data(np.hstack([img, painel]))
    escritor.close()
    plt.close(fig)
    print(f"vídeo → {caminho}  ({len(quadros)} quadros, {len(quadros) / fps:.1f} s)")
    return caminho
