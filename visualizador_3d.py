from pathlib import Path
import numpy as np


def construir_nuvem_global(keyframes: list, poses: np.ndarray, passo_nuvem: int = 2, max_pts_por_kf: int = 350):
    """Projeta os pontos 3D locais de cada keyframe para o referencial global usando as poses dadas."""
    pontos_globais = []
    for idx in range(0, len(keyframes), passo_nuvem):
        pts_loc = keyframes[idx]["pts3d_local"]
        if len(pts_loc) == 0:
            continue
        if len(pts_loc) > max_pts_por_kf:
            pts_loc = pts_loc[:max_pts_por_kf]
        T = poses[idx]
        pts_h = np.hstack([pts_loc, np.ones((len(pts_loc), 1))])
        pts_w = (T @ pts_h.T).T[:, :3]
        pontos_globais.append(pts_w)
    return np.vstack(pontos_globais) if pontos_globais else np.zeros((0, 3))


def salvar_ply(caminho: Path, pontos: np.ndarray, cor_rgb=(200, 200, 200)):
    """Exporta nuvem de pontos 3D em formato ASCII PLY (compatível com MeshLab e CloudCompare)."""
    cores = np.tile(np.array(cor_rgb, dtype=np.uint8), (len(pontos), 1))
    with open(caminho, "w", encoding="utf-8") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {len(pontos)}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write("end_header\n")
        for p, c in zip(pontos, cores):
            f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {c[0]} {c[1]} {c[2]}\n")


def exportar_visualizacao_3d(keyframes: list, poses_vo: np.ndarray, poses_slam: np.ndarray, dir_saida: Path):
    nuvem_vo = construir_nuvem_global(keyframes, poses_vo)
    nuvem_slam = construir_nuvem_global(keyframes, poses_slam)

    salvar_ply(dir_saida / "mapa_3d_sem_loop.ply", nuvem_vo, cor_rgb=(220, 80, 80))
    salvar_ply(dir_saida / "mapa_3d_com_loop.ply", nuvem_slam, cor_rgb=(80, 170, 255))
    print(f"[Saída] Nuvens 3D (.ply) salvas em: {dir_saida}")

    try:
        import plotly.graph_objects as go

        # Subamostra para manter o HTML leve e fluido no navegador
        pts_s = nuvem_slam[::3]
        fig = go.Figure()
        fig.add_trace(
            go.Scatter3d(
                x=pts_s[:, 0],
                y=pts_s[:, 2],
                z=-pts_s[:, 1],  # Inverte Y da câmera para altura apontar para cima
                mode="markers",
                marker=dict(size=1.5, color=-pts_s[:, 1], colorscale="Viridis", opacity=0.75),
                name="Nuvem 3D (Pós-Loop Closure)",
            )
        )
        fig.add_trace(
            go.Scatter3d(
                x=poses_vo[:, 0, 3],
                y=poses_vo[:, 2, 3],
                z=-poses_vo[:, 1, 3],
                mode="lines",
                line=dict(color="red", width=3, dash="dash"),
                name="Trajetória 3D (Sem Loop)",
            )
        )
        fig.add_trace(
            go.Scatter3d(
                x=poses_slam[:, 0, 3],
                y=poses_slam[:, 2, 3],
                z=-poses_slam[:, 1, 3],
                mode="lines+markers",
                marker=dict(size=2.5, color="blue"),
                line=dict(color="blue", width=4),
                name="Trajetória 3D (Com Loop Closure)",
            )
        )
        fig.update_layout(
            title="Reconstrução 3D e Trajetória SLAM — KITTI Sequência 07",
            scene=dict(xaxis_title="X (m)", yaxis_title="Z (m)", zaxis_title="Altura -Y (m)", aspectmode="data"),
            margin=dict(l=0, r=0, b=0, t=40),
        )
        caminho_html = dir_saida / "mapa_3d_interativo.html"
        fig.write_html(str(caminho_html))
        print(f"[Saída] Visualizador 3D interativo salvo em: {caminho_html}")
    except ImportError:
        print("[Aviso] Instale 'plotly' (pip install plotly) para gerar também o HTML 3D interativo.")