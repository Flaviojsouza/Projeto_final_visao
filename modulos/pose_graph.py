import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from .odometria import inverter_se3


def se3_para_vetor6(T: np.ndarray) -> np.ndarray:
    rvec, _ = cv2.Rodrigues(T[:3, :3])
    return np.hstack([rvec.ravel(), T[:3, 3]])


def vetor6_para_se3(v: np.ndarray) -> np.ndarray:
    R, _ = cv2.Rodrigues(v[:3])
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = v[3:6]
    return T


def otimizar_pose_graph(keyframes: list, arestas_loop: list, peso_loop: float = 15.0):
    """
    Otimiza globalmente todas as poses dos keyframes em SE(3) usando Least Squares esparso.
    Retorna a lista de poses otimizadas (Nx4x4).
    """
    n = len(keyframes)
    if len(arestas_loop) == 0:
        print("[PGO] Nenhuma aresta de loop encontrada; mantendo poses da odometria.")
        return np.array([kf["pose"] for kf in keyframes])

    # Arestas sequenciais de odometria: T_i_i+1 = inv(Pose_i) @ Pose_{i+1}
    arestas = []
    for i in range(n - 1):
        T_rel = inverter_se3(keyframes[i]["pose"]) @ keyframes[i + 1]["pose"]
        arestas.append((i, i + 1, T_rel, 1.0))

    # Arestas de fechamento de loop (com peso maior para fechar a deriva)
    for loop in arestas_loop:
        arestas.append((loop["id_i"], loop["id_j"], loop["T_ij"], peso_loop))

    # Vetor inicial de parâmetros (nós 1 .. n-1; nó 0 fica fixo na origem)
    x0 = np.hstack([se3_para_vetor6(keyframes[i]["pose"]) for i in range(1, n)])

    # Matriz de esparsidade da Jacobiana para acelerar a otimização
    num_residuos = 6 * len(arestas)
    num_params = 6 * (n - 1)
    sparsity = lil_matrix((num_residuos, num_params), dtype=int)

    for idx_a, (i, j, _, _) in enumerate(arestas):
        linhas = slice(6 * idx_a, 6 * (idx_a + 1))
        if i > 0:
            sparsity[linhas, 6 * (i - 1) : 6 * i] = 1
        if j > 0:
            sparsity[linhas, 6 * (j - 1) : 6 * j] = 1

    pose_0 = keyframes[0]["pose"]

    def funcao_residuo(x):
        poses = [pose_0] + [vetor6_para_se3(x[6 * k : 6 * (k + 1)]) for k in range(n - 1)]
        res = np.empty(num_residuos, dtype=np.float64)
        for idx_a, (i, j, T_medido, peso) in enumerate(arestas):
            T_estimado = inverter_se3(poses[i]) @ poses[j]
            T_erro = inverter_se3(T_medido) @ T_estimado
            erro_6d = se3_para_vetor6(T_erro)
            # Dá peso equilibrado entre rotação (rad) e translação (m)
            erro_6d[:3] *= 10.0
            res[6 * idx_a : 6 * (idx_a + 1)] = peso * erro_6d
        return res

    print(f"[PGO] Otimizando grafo com {n} nós e {len(arestas)} arestas ({len(arestas_loop)} loops)...")
    sol = least_squares(
        funcao_residuo,
        x0,
        jac_sparsity=sparsity,
        method="trf",
        ftol=1e-6,
        xtol=1e-6,
        max_nfev=150,
    )
    print(f"[PGO] Concluído | Custo inicial: {funcao_residuo(x0) @ funcao_residuo(x0):.2f} -> Final: {sol.cost * 2:.2f}")

    poses_otimizadas = [pose_0] + [
        vetor6_para_se3(sol.x[6 * k : 6 * (k + 1)]) for k in range(n - 1)
    ]
    return np.array(poses_otimizadas)