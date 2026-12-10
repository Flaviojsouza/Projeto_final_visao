# Núcleo Algorítmico do SLAM (`modulos/`)

Este diretório constitui o pacote Python central do projeto `Projeto_final_visao`. Ele encapsula toda a lógica matemática, geométrica e de otimização necessária para transformar sequências de imagens estéreo em uma trajetória corrigida e um mapa tridimensional consistente.

A estrutura foi projetada sob o princípio de **separação de responsabilidades**, dividindo o sistema nas camadas clássicas de **Front-End** (percepção sensorial e rastreamento local), **Detecção de Revisita** (*Place Recognition*), **Back-End** (otimização global) e **Avaliação Quantitativa**.

## 📁 Estrutura Interna do Pacote

```
modulos/
├── __init__.py       # Inicializador do pacote Python e exportação das interfaces públicas
├── odometria.py      # Front-End: extração de features, triangulação estéreo e estimativa PnP
├── loop_closure.py   # Reconhecimento de lugares e validação geométrica de fechamento de ciclo
├── pose_graph.py     # Back-End: modelagem do grafo em SE(3) e otimização não linear
└── metricas.py       # Cálculo de métricas de erro (ATE e RPE) contra o Ground Truth

```

## 🧩 Detalhamento dos Módulos

### 1. `odometria.py` — *Front-End* e Odometria Visual Estéreo

Responsável por processar os pares de imagens quadro a quadro, reconstruir a geometria local 3D e estimar o movimento relativo incremental do veículo entre instantes consecutivos ($t-1 \rightarrow t$).

* **Principais Responsabilidades:**

  * **Extração de Características:** Detecta pontos-chave (*keypoints*) e calcula descritores binários (como ORB) nas imagens esquerda (`image_0`) e direita (`image_1`).

  * **Casamento Estéreo (*Stereo Matching*):** Associa pontos entre a câmera esquerda e direita aplicando restrições epipolares rigorosas (mesma linha horizontal $|v_L - v_R| \le \epsilon$, disparidade positiva $d = u_L - u_R > 0$ e teste de razão de Lowe).

  * **Triangulação 3D:** Converte os pares 2D válidos em coordenadas tridimensionais $\mathbf{X} = [X, Y, Z]^T$ no referencial da câmera atual usando a distância focal $f_x$ e o *baseline* $b$, descartando pontos com profundidade fora da faixa confiável (ex.: $Z > 50\text{ m}$).

  * **Rastreamento Temporal e PnP + RANSAC:** Realiza o casamento de descritores entre o quadro anterior ($t-1$) e o atual ($t$), resolvendo o problema *Perspective-n-Point* (PnP) com RANSAC para obter a rotação $R$ e a translação $\mathbf{t}$ relativas, filtrando pontos pertencentes a objetos móveis na cena.

* **Entradas e Saídas:**

  * **Entradas:** Pares de imagens estéreo ($I_L, I_R$), matriz intrínseca $K$ e *baseline* $b$.

  * **Saídas:** Transformação relativa $T_{t-1, t} \in SE(3)$, pose global acumulada $T_t$, nuvem de pontos 3D local e banco de descritores do quadro.

### 2. `loop_closure.py` — Detecção e Validação de Fechamento de Ciclo

Atua como a memória espacial de longo prazo do sistema, identificando quando o veículo retorna a uma região já mapeada anteriormente para eliminar o erro acumulado (*drift*).

* **Principais Responsabilidades:**

  * **Indexação de Histórico:** Mantém um repositório dos quadros-chave (*keyframes*) processados ao longo do percurso, armazenando seus descritores visuais e pontos 3D associados.

  * **Busca de Candidatos:** Para o quadro atual $t$, pesquisa quadros históricos $k$ respeitando uma janela de exclusão temporal ($t - k > \text{min\_frame\_gap}$) para evitar falsas detecções com quadros imediatamente vizinhos.

  * **Verificação Geométrica Rigorosa:** Quando um candidato $k$ apresenta alta similaridade visual (grande número de correspondências de descritores), o módulo executa um alinhamento geométrico 3D-2D via **PnP + RANSAC** entre os pontos 3D do quadro $k$ e os pontos 2D do quadro $t$.

  * **Geração de Evidência:** Caso o número de *inliers* geométricos supere o limiar de segurança (`min_loop_inliers`), o fechamento é confirmado, a restrição relativa $T_{k, t}$ é calculada e a imagem visual `evidencia_loop_closure.png` é salva.

* **Entradas e Saídas:**

  * **Entradas:** Índice do quadro atual, imagem/descritores atuais, pontos 3D e histórico de quadros anteriores.

  * **Saídas:** Lista de restrições de ciclo confirmadas $(k, t, T_{k, t})$ e registros visuais das correspondências.

### 3. `pose_graph.py` — *Back-End* e Otimização Global

Constrói a representação topológica e métrica de toda a trajetória e executa a otimização não linear para distribuir o erro acumulado quando um ciclo é fechado.

* **Principais Responsabilidades:**

  * **Construção do Grafo:** Modela cada pose da câmera $T_i \in SE(3)$ como um **vértice** e cada medição de movimento relativo como uma **aresta**:

    * *Arestas de Odometria:* Conectam vértices sequenciais $(i, i+1)$ com base nas estimativas de `odometria.py`.

    * *Arestas de Loop Closure:* Conectam vértices distantes no tempo $(k, t)$ descobertos por `loop_closure.py`, geralmente com maior peso na matriz de informação $\Omega_{kt}$ para forçar o fechamento.

  * **Parametrização e Otimização:** Converte as poses e resíduos para a álgebra de Lie $\mathfrak{se}(3)$ (vetor de 6 parâmetros: 3 de rotação via vetor de Rodrigues e 3 de translação) e utiliza otimização de mínimos quadrados não lineares (ex.: *Levenberg-Marquardt* ou *Trust Region Reflective* via `scipy.optimize.least_squares`) mantendo a pose inicial $T_0$ fixa como âncora.

  * **Atualização do Mapa 3D:** Após convergir para as poses otimizadas $\{T_0^*, T_1^*, \dots, T_n^*\}$, reprojeta as nuvens de pontos locais de cada quadro para gerar o mapa global corrigido (`mapa_3d_com_loop.ply`).

* **Entradas e Saídas:**

  * **Entradas:** Lista de poses brutas da odometria, arestas sequenciais e arestas de *loop closure*.

  * **Saídas:** Lista de poses globalmente otimizadas e nuvens de pontos 3D consolidadas (antes e depois da otimização).

### 4. `metricas.py` — Avaliação Quantitativa e Benchmarking

Fornece ferramentas matemáticas rigorosas para medir a precisão do sistema SLAM comparando as estimativas geradas contra o *Ground Truth* (`dados_07/07.txt`).

* **Principais Responsabilidades:**

  * **Carregamento e Alinhamento:** Lê as matrizes $3 \times 4$ do arquivo `07.txt` e alinha os sistemas de coordenadas quando necessário.

  * **Cálculo de ATE (*Absolute Trajectory Error*):** Computa o erro quadrático médio (RMSE), erro médio, mediana e desvio padrão das distâncias euclidianas entre as posições estimadas $\hat{\mathbf{t}}_i$ e as posições reais $\mathbf{t}_i^{\text{GT}}$ em cada quadro $i$.

  * **Cálculo de RPE (*Relative Pose Error*):** Avalia o desvio local de translação (em porcentagem ou metros) e de rotação (em graus por metro) em sub-segmentos da trajetória.

  * **Comparação Antes vs. Depois:** Gera o relatório estatístico demonstrando a redução percentual do erro proporcionada pela ativação do *Loop Closure* e do `pose_graph.py`.

* **Entradas e Saídas:**

  * **Entradas:** Trajetória estimada (sem loop), trajetória otimizada (com loop) e poses de referência (`07.txt`).

  * **Saídas:** Dicionário/relatório de métricas numéricas (RMSE ATE, RPE translacional e angular) exibido no console e utilizado nos gráficos de resultado.

### 5. `__init__.py` — Interface do Pacote

Arquivo de inicialização que marca o diretório `modulos/` como um pacote Python importável e expõe as classes e funções principais diretamente para o script orquestrador `main.py` (permitindo importações limpas como `from modulos import ...`).

## 🔄 Fluxo de Integração Entre os Módulos

```
[dados_07] ──► odometria.py (Poses Brutas + Nuvem Local + Descritores)
                    │
                    ├──► loop_closure.py (Detecta revisita e gera Aresta de Fechamento)
                    │           │
                    ▼           ▼
               pose_graph.py (Otimiza o Grafo em SE(3) e corrige Mapa 3D)
                    │
                    ▼
               metricas.py ◄── [dados_07/07.txt (Ground Truth)]
                    │
                    ▼
              [resultados/] (Gráficos, Relatórios e Nuvens .ply)

```