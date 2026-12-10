from pathlib import Path
from modulos.odometria import OdometriaVisualEstereo, carregar_calibracao, carregar_ground_truth
from modulos.loop_closure import DetectorLoopClosure
from modulos.pose_graph import otimizar_pose_graph
from modulos.metricas import gerar_graficos_comparativos, salvar_imagem_loop_matches
from visualizador_3d import exportar_visualizacao_3d


def main():
    base_dir = Path(__file__).resolve().parent
    dir_dados = base_dir / "dados_07"
    dir_saida = base_dir / "resultados"

    print("1. Carregando calibração e ground truth do KITTI 07...")
    K, baseline, _, _ = carregar_calibracao(dir_dados / "calib.txt")
    poses_gt_all = carregar_ground_truth(dir_dados / "07.txt")
    print(f"   Baseline estéreo: {baseline:.4f} m | Total de frames GT: {len(poses_gt_all)}")

    print("\n2. Executando Front-End (Odometria Visual Estéreo)...")
    vo = OdometriaVisualEstereo(K=K, baseline=baseline, nfeatures=3000)
    # passo_kf=2 seleciona 1 keyframe a cada 2 frames (~551 keyframes no total)
    _, keyframes = vo.executar_sequencia(dir_dados, max_frames=None, passo_kf=2)

    poses_vo_kf = [kf["pose"] for kf in keyframes]
    indices_frames = [kf["frame_idx"] for kf in keyframes]
    poses_gt_kf = poses_gt_all[indices_frames]

    print("\n3. Executando Detector de Loop Closure...")
    detector = DetectorLoopClosure(K=K, num_palavras=400, min_gap_kf=100)
    arestas_loop = detector.detectar_loops(keyframes, top_k=5, limiar_sim=0.22)

    print("\n4. Executando Back-End (Pose Graph Optimization em SE(3))...")
    import numpy as np
    poses_vo_kf = np.array(poses_vo_kf)
    poses_slam_kf = otimizar_pose_graph(keyframes, arestas_loop, peso_loop=15.0)

    print("\n5. Gerando métricas, gráficos e nuvens 3D...")
    gerar_graficos_comparativos(poses_vo_kf, poses_slam_kf, poses_gt_kf, arestas_loop, dir_saida)
    salvar_imagem_loop_matches(keyframes, arestas_loop, dir_saida)
    exportar_visualizacao_3d(keyframes, poses_vo_kf, poses_slam_kf, dir_saida)


if __name__ == "__main__":
    main()