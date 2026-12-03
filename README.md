# ECOM062 — Projeto 2: cinemática e controle de velocidade do UR5e no MuJoCo

Robô: **Universal Robots UR5e** (6 juntas rotativas), modelo do
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/universal_robots_ur5e)
(licença Apache-2.0, em `simulacao/LICENSE`).

> A ferramenta precisa se mover de um jeito; o que eu mando para cada motor, a cada instante — e onde isso deixa de funcionar?

**Aplicação:** célula de **aplicação de cola em peças sobre uma esteira** (`simulacao/celula.xml`: esteira, mesa, caixas e bico aplicador no flange). O Projeto 1 era opcional e não foi feito, então a aplicação foi definida aqui, seguindo o que ele pedia (cenário coerente com o uso industrial do robô). Cobots UR são usados em colagem, vedação e inspeção em linha, e o próprio controlador UR tem a função *conveyor tracking*.

## Instalação

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
export MUJOCO_GL=egl          # renderização offscreen (figuras do simulador e vídeos)
```

## Como rodar (sempre a partir da raiz do repositório)

| Parte | Comando | Saídas em `figuras/` |
|---|---|---|
| A — FK × simulador | `.venv/bin/python -m testes.parteA_fk` | `parteA_fk.csv` |
| B — IK, ida e volta, 8 soluções | `.venv/bin/python -m testes.parteB_ik` | `parteB_ida_volta.csv`, `parteB_8_solucoes.png/.csv` |
| C — J, singularidades, w, elipsoides | `.venv/bin/python -m testes.parteC_jacobiana` | `parteC_*.png/.csv` |
| D — cenário 1 | `.venv/bin/python -m cenarios.cenario1 [--video]` | `cenario1_tres_paineis.png`, `cenario1.csv`, `cenario1.mp4` |
| D — cenário 2 | `.venv/bin/python -m cenarios.cenario2 [--video] [--exato] [--varredura]` | `cenario2_*` |
| D — cenário 3 | `.venv/bin/python -m cenarios.cenario3 [--video]` | `cenario3_*` |
| Ao vivo (viewer) | `.venv/bin/python -m cenarios.ao_vivo 1 \| 2 [--pinv] \| 3 [--sem-ff] \| sing` | — |
| Tudo | `./rodar_tudo.sh` | todas as figuras e CSVs |

## Estrutura

```
cinematica/   ur5e.py (DH, limites, fkine) · ikine.py (analítica 8 soluções + numérica DLS)
              jacobiana.py (J geométrica, diferenças finitas, det J fechado)
              manipulabilidade.py (w, κ, σ_min, elipsoides) · controle.py (resolved-rate pinv/DLS + limites)
cenarios/     nucleo.py (laço de controle, perfil trapezoidal, figura de 3 painéis) · video.py
              cenario1.py · cenario2.py · cenario3.py · ao_vivo.py
simulacao/    ur5e.xml / scene.xml (originais do Menagerie)
              ur5e_vel.xml / scene_vel.xml (atuadores de VELOCIDADE + bico visual) · celula.xml (esteira)
              sim.py · render.py
testes/       parteA_fk.py · parteB_ik.py · parteC_jacobiana.py
figuras/      PNG + CSV + MP4 gerados
IA.md         diário de uso de IA
```

---

# Relatório

## Modelo cinemático (DH padrão)

$A_i = \mathrm{Rot}_z(\theta_i)\,\mathrm{Trans}_z(d_i)\,\mathrm{Trans}_x(a_i)\,\mathrm{Rot}_x(\alpha_i)$,
$T_0^6(q) = A_1 \cdots A_6$. Base {0} = mundo do MuJoCo, {6} = flange (`attachment_site`).

| i | a [m] | α | d [m] (Menagerie) | d [m] (folha de dados) |
|---|---|---|---|---|
| 1 | 0 | π/2 | 0,163 | 0,1625 |
| 2 | −0,425 | 0 | 0 | 0 |
| 3 | −0,392 | 0 | 0 | (a3 = −0,3922) |
| 4 | 0 | π/2 | 0,134 | 0,1333 |
| 5 | 0 | −π/2 | 0,100 | 0,0997 |
| 6 | 0 | 0 | 0,100 | 0,0996 |

Não há offset de junta nem transformação extra de base ou ferramenta: o zero do Menagerie coincide com o zero DH.

**Limites adotados:** posição ±360° (folha de dados), exceto o cotovelo, que fica em ±180° (limite do MJCF, por autocolisão); velocidade **180°/s** em todas as juntas.

## Parte A — FK validada (12 configurações: home, zero, um limite por junta e 4 aleatórias)

| parâmetros | erro máx. posição | erro máx. orientação |
|---|---|---|
| cotas do Menagerie | **0,000 mm** | 3e-6° (ruído do `arccos`) |
| cotas da folha de dados | **1,45 mm** ✗ | 3e-6° |

O critério é atendido com os parâmetros do modelo simulado. Com as cotas oficiais o erro chega a 1,45 mm e reprova. A causa é que o Menagerie arredonda as cotas ao milímetro (d4 = 0,134 contra 0,1333; a3 = 0,392 contra 0,3922 …): o erro é **só de posição**, porque as rotações não mudam. Tabela completa: `figuras/parteA_fk.csv`.

## Parte B — IK

* **Analítica** (Hawkins): até **8 soluções** (ombro esq./dir. × punho cima/baixo × cotovelo cima/baixo). Ver `parteB_8_solucoes.png`: as 8 renderizadas no MuJoCo, todas com erro < 1e-9 mm.
* **Escolha da solução:** respeitar os limites de junta (testando também q ± 2π) → (opcional) não atravessar o chão → menor ‖q − q_ref‖, o que dá continuidade ao movimento.
* **Nunca devolve lixo:** `IKErro` com o motivo para pose fora do alcance, para centro do punho dentro do cilindro r < d4 em torno do eixo 1 e para pose sem solução dentro dos limites.

| ida e volta (N = 500) | sucesso | erro máx. pos. | erro máx. rot. | iterações médias |
|---|---|---|---|---|
| analítica | **100 %** | 1,2e-11 mm | 1,7e-6° | — |
| numérica (DLS iterativo + reinícios) | 97,4 % | 1,0e-7 mm | 1,7e-6° | 59,7 (sucessos) |

## Parte C — cinemática diferencial

**Jacobiana geométrica 6×6**, no referencial da base, para o ponto do flange. Validação em 20 configurações:
diferenças finitas → erro máx. **2,5e-10**; `mj_jacSite` do MuJoCo → **8e-16**.

**Singularidades** — fatoração verificada numericamente (erro 3e-17):

$$\det J = a_2 a_3 \,\sin q_3 \,\sin q_5 \,\big(a_2\cos q_2 + a_3\cos(q_2+q_3) + d_5\sin(q_2+q_3+q_4)\big)$$

| família | condição | tipo | o que "some" (u_min, `parteC_singularidades.png`) |
|---|---|---|---|
| cotovelo | sin q3 = 0 | **fronteira** (braço esticado ou dobrado) | velocidade radial: a ferramenta não se afasta mais da base |
| punho | sin q5 = 0 | **interna** | eixo 6 paralelo aos eixos 2, 3 e 4 (eixos 4 e 6 paralelos, a d5 = 0,1 m): perde-se uma rotação da ferramenta |
| ombro | a2c2 + a3c23 + d5s234 = 0 | **interna** | punho no plano dos eixos 1 e 2: perde-se um movimento lateral |

**Mapa de w** (`parteC_mapa_w.png`): planos (q2, q3) e (q3, q5), com as curvas dos três fatores sobrepostas. As regiões escuras coincidem com elas.

**Elipsoides** (`parteC_elipsoides.png`), velocidade linear com orientação mantida (ω = 0):

| configuração | κ | volume ∝ |
|---|---|---|
| q3 = 90° (bem condicionada) | 1,9 | 0,040 |
| q3 = 30° (intermediária) | 6,7 | 0,025 |
| q3 = 3° (perto da singularidade) | **69** | 0,003 |

O elipsoide de J_v 3×6 (orientação livre) quase não muda (κ 2,3 → 9,6), porque os punhos compensam. Por isso a singularidade se define pela J 6×6 (ver IA.md, episódio 3).

## Parte D — controle de velocidade

**Lei de controle:** $\dot q = J^{\dagger}(q)\,\big(\dot x_d + K(x_d - x)\big)$, com K = 5 s⁻¹ e erro de orientação = log(R_d Rᵀ) como vetor de rotação.

**Modo velocidade no MuJoCo:** atuadores `<velocity kv>` com `ctrl = q̇` (τ = kv(q̇_cmd − q̇)) e `ctrlrange = ±π rad/s`. A gravidade é compensada pelo `gravcomp` dos elos, como faz internamente o controlador do UR no `speedj`.

**Limites:**
1. posição: se a junta está a menos de 2° do limite e o comando aponta para fora, q̇_i = 0;
2. velocidade: **escalonamento uniforme** q̇ ← q̇ / max(|q̇_i|/q̇max). Isso preserva a direção do movimento: o robô desacelera sem sair da reta.

**Medição:** os gráficos usam q, q̇, a pose e a velocidade do site lidos do MuJoCo.

### Cenário 1 — "cordão de solda": reta de 60 cm, perfil trapezoidal (0,10 m/s, 0,25 m/s²), ferramenta para baixo
* Erro máx. de posição **0,30 mm**; erro máx. de orientação 0,006°; σ_min ≥ 0,24 o tempo todo (longe de singularidade).
* O erro constante de **0,20 mm** no trecho de cruzeiro é v·Δt = 0,1 m/s × 2 ms: o atraso de um passo de controle.

### Cenário 2 — reta que tangencia a singularidade de punho (q5 mínimo = 1°)

| | pseudo-inversa | DLS (ε = 0,06, λ_max = 0,08) |
|---|---|---|
| q̇ pedido (pico) | **485°/s** | 70°/s |
| tempo escalonado | 0,54 s | 0 |
| erro máx. pos. / rot. | 7,8 mm / 0,04° | 19,6 mm / 1,7° |

**Leitura:**
* A pseudo-inversa obedece à tarefa a qualquer custo: pede 2,7× o limite, é escalonada, o robô desacelera e o erro sobe.
* O DLS limita a velocidade e aceita errar *na direção singular*. Ele "corta caminho" pela própria singularidade (w → 0), em vez de girar o punho 180°.
* Ao **cruzar exatamente** a singularidade (`--exato`), a pinv passa sem problema (15°/s): o perigo é passar *perto*.
* A escolha de λ vem da varredura `--varredura` (`cenario2_varredura_lambda.png`).

### Cenário 3 — cordão de cola sobre peça em esteira a 0,08 m/s (conveyor tracking)

**Tarefa:**
* A) esperar acima da esteira;
* B) sincronizar com a peça (min-jerk);
* C) depositar um cordão circular de r = 3,5 cm **sobre a peça em movimento**, com a ponta do bico a 5 mm;
* D) recuar.

A referência é $x_d(t) = p_{peça}(t) + o(t)$ e $\dot x_d = v_{esteira} + \dot o(t)$.

**Por que exige controle de velocidade:** o alvo nunca para, então não existe "pose final" para uma IK ponto a ponto. A velocidade da esteira tem de entrar como **feedforward** (`cenario3_feedforward.png`):

| | erro máx. rastreamento | erro radial do cordão (máx. / médio) |
|---|---|---|
| com feedforward ẋ_d | **0,52 mm** | 0,25 / 0,09 mm |
| sem feedforward (só K·e) | 38,7 mm | 19,1 / 7,5 mm |

Sem feedforward o erro fica em ~v/K = 16 mm enquanto o robô só segue a peça. Durante o círculo, a velocidade relativa se soma à da esteira e o erro passa disso. O cordão sai deslocado e encolhido.

**O que revelou sobre o robô** (`cenario3_janela.png`):
* A peça só pode ser trabalhada em y ∈ [−0,73; 0,73] m. Fora disso σ_min cai abaixo de ε: é a singularidade de **fronteira**, com o braço esticado.
* Com a tarefa durando 6,8 s, a esteira pode andar no máximo a ≈ 0,21 m/s.
* **w e σ_min discordam:** w é máximo perto da borda, justamente onde σ_min despenca. A manipulabilidade "volumétrica" esconde a direção que está sumindo, e σ_min é o indicador que importa para o controle.

## Discussão (resumo)

* O modelo do simulador **é** o modelo cinemático: com as cotas certas, FK e J batem com o MuJoCo a 1e-15. A maior fonte de discrepância foi a diferença entre as cotas da folha de dados e as do modelo.
* Perto de singularidade, a pseudo-inversa mantém a tarefa e estoura a velocidade. O DLS mantém a velocidade e abre mão da tarefa na direção singular. O escalonamento uniforme de q̇ é o que garante, nos dois casos, que o robô real nunca receba comandos acima do limite.
* Cruzar exatamente uma singularidade pode ser inofensivo. Passar *perto* é o caso perigoso.
* Com alvo em movimento, o termo ẋ_d é o que transforma "chegar atrasado 16 mm" em "seguir com < 1 mm".
