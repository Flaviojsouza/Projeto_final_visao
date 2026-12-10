from pathlib import Path
import cv2
import matplotlib.pyplot as plt
import numpy as np


def calcular_ate_rmse(poses_est: np.ndarray, poses_gt: np.ndarray) -> float:
    """Calcula o erro quadratico médio absoluto de posicao (ATE RMSE) em metros."""
    pos_est = poses_est[:, :3, 3]
    pos_gt = poses_gt[:, :3, 3]
    erros = np.linalg.norm(pos_est - pos_gt, axis=1)
    return float(np.sqrt(np.mean(erros**2)))


def gerar_graficos_comparativos(
    poses_vo: np.ndarray,
    poses_slam: np.ndarray,
    poses_gt: np.ndarray,
    arestas_loop: list,
    dir_saida: Path,
):
    dir_saida.mkdir(parents=True, exist_ok=True)
    ate_vo = calcular_ate_rmse(poses_vo, poses_gt)
    ate_slam = calcular_ate_rmse(poses_slam, poses_gt)

    erro_final_vo = np.linalg.norm(poses_vo[-1, :3, 3] - poses_gt[-1, :3, 3])
    erro_final_slam = np.linalg.norm(poses_slam[-1, :3, 3] - poses_gt[-1, :3, 3])

    print("\n" + "=" * 55)
    print(f"ATE RMSE (Sem Loop Closure - VO Pura): {ate_vo:.3f} m")
    print(f"ATE RMSE (Com Loop Closure - SLAM)   : {ate_slam:.3f} m")
    print(f"Erro na chegada (VO -> SLAM)         : {erro_final_vo:.2f} m -> {erro_final_slam:.2f} m")
    print("=" * 55 + "\n")

    fig, axes = plt.subplots(1, 2, figsize=(15, 6.5))

    # Painel 1: Trajetória Top-Down (X vs Z)
    ax1 = axes[0]
    ax1.plot(poses_gt[:, 0, 3], poses_gt[:, 2, 3], "k--", linewidth=2.0, label="Ground Truth (KITTI)")
    ax1.plot(poses_vo[:, 0, 3], poses_vo[:, 2, 3], "r-", linewidth=1.6, alpha=0.85, label=f"Odometria Pura (ATE: {ate_vo:.2f} m)")
    ax1.plot(poses_slam[:, 0, 3], poses_slam[:, 2, 3], "b-", linewidth=2.0, label=f"Com Loop Closure (ATE: {ate_slam:.2f} m)")

    ax1.scatter(poses_gt[0, 0, 3], poses_gt[0, 2, 3], c="green", s=90, zorder=5, label="Início (Frame 0)")

    # Desenha elos de fechamento de loop encontrados
    for idx, loop in enumerate(arestas_loop):
        pi = poses_slam[loop["id_i"], :3, 3]
        pj = poses_slam[loop["id_j"], :3, 3]
        lbl = "Elo de Loop Closure" if idx == 0 else None
        ax1.plot([pi[0], pj[0]], [pi[2], pj[2]], color="limegreen", linewidth=2.2, zorder=6, label=lbl)

    ax1.set_title("Trajetória 2D Superior (Plano X-Z)")
    ax1.set_xlabel("X (metros)")
    ax1.set_ylabel("Z (metros)")
    ax1.axis("equal")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="best", fontsize=9)

    # Painel 2: Erro acumulado ao longo dos keyframes
    ax2 = axes[1]
    err_vo = np.linalg.norm(poses_vo[:, :3, 3] - poses_gt[:, :3, 3], axis=1)
    err_slam = np.linalg.norm(poses_slam[:, :3, 3] - poses_gt[:, :3, 3], axis=1)
    ax2.plot(err_vo, "r-", linewidth=1.8, label="Erro Absoluto - Odometria Pura")
    ax2.plot(err_slam, "b-", linewidth=2.0, label="Erro Absoluto - Pós-Pose Graph")
    ax2.set_title("Evolução do Erro de Translação ao Longo do Percurso")
    ax2.set_xlabel("Índice do Keyframe")
    ax2.set_ylabel("Erro Euclidiano 3D (metros)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="best", fontsize=9)

    plt.tight_layout()
    caminho_fig = dir_saida / "comparacao_trajetoria.png"
    plt.savefig(caminho_fig, dpi=200)
    plt.close()
    print(f"[Saída] Gráfico comparativo salvo em: {caminho_fig}")


def salvar_imagem_loop_matches(keyframes: list, arestas_loop: list, dir_saida: Path):
    """Salva uma imagem lado a lado mostrando os inliers SIFT do melhor loop detectado."""
    if not arestas_loop:
        return
    melhor = max(arestas_loop, key=lambda x: x["n_inliers"])
    kf_i = keyframes[melhor["id_i"]]
    kf_j = keyframes[melhor["id_j"]]

    img_i = cv2.imread(kf_i["caminho_img"])
    img_j = cv2.imread(kf_j["caminho_img"])

    kps_i = [cv2.KeyPoint(float(pt[0]), float(pt[1]), 5) for pt in kf_i["pts2d"]]
    kps_j = [cv2.KeyPoint(float(pt[0]), float(pt[1]), 5) for pt in kf_j["pts2d"]]
    dmatches = [cv2.DMatch(i, j, 0) for i, j in melhor["pares_inliers"]]

    vis = cv2.drawMatches(
        img_i,
        kps_i,
        img_j,
        kps_j,
        dmatches,
        None,
        matchColor=(0, 255, 0),
        flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS,
    )
    caminho_img = dir_saida / "evidencia_loop_closure.png"
    cv2.imwrite(str(caminho_img), vis)
    print(f"[Saída] Imagem de correspondências do loop salva em: {caminho_img}")