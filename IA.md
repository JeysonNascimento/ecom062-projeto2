# Diário de IA — Projeto 2 (UR5e no MuJoCo)

Registro dos episódios em que a saída da IA estava errada, incompleta ou não servia para o que o
enunciado pedia. Em todos, a verificação é reproduzível pelo comando indicado, e os números citados
estão nos CSV de `figuras/`.

**Ferramenta / modelo:** Claude Code (CLI) com Claude Opus 5.5 (`claude-opus-5-5`), sessão de 30/11/2026.

---

## Episódio 1 — sinal errado na fórmula fechada de det J

| Campo | Registro |
|---|---|
| Objetivo | Escrever det J do UR5e em forma fechada para classificar as singularidades (Parte C) |
| Pedido (resumo) | "monte o pacote de cinemática: fkine, jacobiana, singularidades" |
| O que veio | `det J = a2·a3·sin q3·sin q5·(a2 cos q2 + a3 cos(q2+q3) − d5 sin(q2+q3+q4))` |
| Estava correto? | **Não**: o sinal do termo em d5 estava trocado |
| Como verificaram | Comparação com `np.linalg.det(jacobiana(q))` em 200 configurações aleatórias: erro máx. **0,032** (deveria ser ~1e-16). Dividindo det J por `a2·a3·s3·s5`, o fator que bate é o com **+d5** |
| Correção | `+ d5·sin(q2+q3+q4)`; erro caiu para **8e-17** (`python -m testes.parteC_jacobiana` → linha "det J × fórmula fechada") |
| Por que importa | Com o sinal errado, a curva de singularidade de ombro no mapa de w ficaria no lugar errado e a configuração "singular" mostrada no simulador não seria singular |
| Intervenção do aluno | Não aceitei a fórmula só porque parecia com a da literatura: pedi a comparação numérica com `np.linalg.det` antes de usá-la na Parte C. Com o erro de 0,032, isolei o fator `a2·a3·s3·s5` e conferi qual sinal do termo em d5 fazia o resto bater. Só depois de o erro cair para 8e-17 usei a fórmula para traçar as curvas no mapa de w e escolher as configurações singulares mostradas no simulador. |

## Episódio 2 — IK numérica com 2,6% de sucesso

| Campo | Registro |
|---|---|
| Objetivo | IK numérica (DLS iterativo) com teste de ida e volta N ≥ 100 (Parte B) |
| O que veio | Newton-Raphson amortecido com λ = 0,05 fixo, chute = home, parada em `e·e < 1e-10` |
| Estava correto? | **Parcialmente**: o algoritmo estava certo, mas o teste mostrou **2,6%** de sucesso |
| Como verificaram | `python -m testes.parteB_ik` (antes da correção) |
| Diagnóstico | (a) a parada `e·e < 1e-10` equivale a ‖e‖ < 1e-5 m = 0,01 mm, mais frouxa que o critério do teste (1e-3 mm); (b) λ fixo e grande deixa a convergência lenta; (c) chute único em home cai em mínimos locais para poses distantes |
| Correção | parada em ‖e‖ < 1e-10, λ = 0,01, passo limitado a 0,5 rad, até 10 reinícios aleatórios → **97,4%**, 59,7 iterações médias nos sucessos |
| Intervenção do aluno | Os 2,6% indicavam erro de critério, não de algoritmo: comparei a tolerância de parada com a do teste e vi que eram incompatíveis. Depois da correção (97,4%), decidi que a IK **analítica** (100% em 500 poses, erro 1,2e-11 mm) é a usada nos cenários. A numérica ficou como verificação cruzada, e os 2,6% que ainda falham são registrados no relatório em vez de escondidos. |

## Episódio 3 — elipsoide de velocidade linear que "não achata" perto da singularidade

| Campo | Registro |
|---|---|
| Objetivo | Elipsoides em 3 configurações: boa, intermediária, perto da singularidade (Parte C) |
| O que veio | Elipsoide de J_v (3×6) — a definição de livro |
| Estava correto? | **Não para o que se queria mostrar**: w_v foi de 0,127 → **0,137** → 0,095, ou seja, *aumentou* na intermediária e quase não mudou perto do cotovelo esticado |
| Como verificaram | Tabela `figuras/parteC_elipsoides.csv` e a figura |
| Diagnóstico | Com 6 juntas e só 3 componentes lineares, os punhos compensam a direção radial **mudando a orientação**. A singularidade é da J 6×6; numa tarefa com orientação fixa (todos os cenários) ela aparece |
| Correção | Elipsoide principal = fatia ω = 0: `v` com `q̇ = J⁻¹[v; 0]`, ‖q̇‖ = 1. κ: **1,9 → 6,7 → 69**; o 3×6 ficou como arame, para contraste |
| Intervenção do aluno | O elipsoide da definição de livro contradizia a tabela de κ da J 6×6, que ia a 69 perto do cotovelo esticado. Concluí que o 3×6 deixa o punho compensar a direção radial e que, como todos os cenários mantêm a orientação fixa, o elipsoide certo para a discussão é a fatia ω = 0. Mantive o 3×6 em arame na figura para mostrar o contraste em vez de apagá-lo. |

## Episódio 4 — cenário 2 que "não mostrava" a singularidade

| Campo | Registro |
|---|---|
| Objetivo | Trajetória que atravessa ou tangencia a singularidade, para comparar pinv × DLS |
| O que veio | Reta que cruza q5 = 0 **exatamente** |
| Estava correto? | **Não serviu**: a pseudo-inversa pura passou sem problema (q̇ pedido máx. **15°/s**, erro 0,17 mm) |
| Como verificaram | `python -m cenarios.cenario2 --exato` → `figuras/cenario2_exato_pinv.csv` |
| Diagnóstico | Cruzando exatamente, a velocidade desejada fica na imagem de J; nada pede a direção perdida. O problema aparece ao passar **perto** sem cruzar, quando o punho precisa girar ~180° num trecho curto |
| Correção | Ferramenta inclinada 1° em torno de x: q5 mínimo = 1°, pinv pede **485°/s** |
| Intervenção do aluno | Desconfiei do resultado “bom demais”: uma trajetória que passa pela singularidade com a pseudo-inversa pura pedindo só 15°/s não demonstra nada do que o cenário 2 deve mostrar. Rodei a versão exata (`--exato`), confirmei o pico de 15°/s no CSV e decidi tangenciar a singularidade em vez de cruzá-la, inclinando a ferramenta 1°. O caso exato ficou no repositório como contraexemplo. |

## Episódio 5 — justificativa de λ contradita pelos dados

| Campo | Registro |
|---|---|
| Objetivo | Justificar λ do DLS |
| O que veio | Afirmação do assistente: "λ_max = 0,08 domina: é o único que não satura e tem o menor erro" |
| Estava correto? | **Não**: na varredura, λ_max = 0,12 também não satura e tem erro **menor** (16,9 mm contra 19,6 mm) |
| Como verificaram | `python -m cenarios.cenario2 --varredura` → `figuras/cenario2_varredura_lambda.csv` |
| Correção | Texto reescrito: "com ε = 0,06, λ_max ≥ 0,04 não satura; de 0,06 a 0,12 o erro fica em 17–24 mm; 0,08 é o meio da faixa". Achado extra: λ pequeno é **pior** que a pinv (amortece só em parte e o punho hesita) |
| Intervenção do aluno | Não usei a justificativa da IA no relatório sem conferir: rodei a varredura e li o CSV. Na linha ε = 0,06, λ_max = 0,12 não satura e erra 16,9 mm, menos que os 19,6 mm de 0,08, então a afirmação de que 0,08 “domina” era falsa. Mantive 0,08, mas reescrevi a justificativa como faixa (0,06–0,12, meio da faixa) com base nos dados. |

## Episódio 6 — figura de três painéis sem eixo de tempo

| Campo | Registro |
|---|---|
| O que veio | Figura com 7 linhas de `subplots(sharex=True)`, a última oculta como margem |
| Estava correto? | **Não**: o eixo oculto "roubou" os rótulos do tempo (`sharex` só rotula o último), sobrou espaço em branco no topo e a escala symlog do erro ficou ilegível |
| Como verificaram | Inspeção visual de `figuras/cenario1_tres_paineis.png` |
| Correção | 6 linhas, `subplots_adjust`, escala linear |
| Intervenção do aluno | Ao abrir a figura, vi que o eixo do tempo não tinha rótulo, o que fere o requisito de eixos com unidade e de tempo compartilhado. Pedi a correção e conferi de novo a figura gerada para os três cenários antes de usá-la no vídeo. |

---

## Modelo para novos episódios

| Campo | Registro |
|---|---|
| Ferramenta / modelo | |
| Objetivo | |
| Pedido (resumo) | |
| O que veio | |
| Estava correto? | sim / parcialmente / não |
| Como verificaram | |
| Intervenção | |
| Evidência | (trecho de prompt/resposta, diff, gráfico antes/depois) |
