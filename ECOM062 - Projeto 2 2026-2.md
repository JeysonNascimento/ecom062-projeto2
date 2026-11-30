
ECOM062 — Robótica · IC/UFAL · 2026.2
**Cinemática e controle de velocidade**

**Contexto**

No Projeto 1 cada aluno escolheu um robô, descreveu sua estrutura e montou um cenário de simulação. Agora o aluno vai **modelar a cinemática desse mesmo robô** e usá-la para **comandar as juntas por velocidade** em tarefas descritas no espaço da ferramenta.  

A pergunta central do projeto:
> A ferramenta precisa se mover de um jeito; o que eu mando para cada motor, a cada instante — e onde isso deixa de funcionar?

**Objetivos de aprendizagem**
Ao final, o aluno deve ser capaz de:
1. Escrever e validar a cinemática direta $T(q)$ do seu robô.
2. Resolver a cinemática inversa (analítica, numérica ou ambas) e discutir múltiplas soluções.
3. Montar a jacobiana $J(q)$, localizar singularidades e medir a manipulabilidade.
4. Controlar o robô em velocidade ($\dot{q} = J^{\dagger}(\dot{x}_d + K e)$) e explicar o que acontece perto de singularidades, em que $J^{\dagger}$ é a pseudoinversa.
5. Usar um assistente de IA (LLM) de forma crítica: saber verificar, perceber quando ele erra e corrigir.

---
**Parte A — Cinemática direta**
- Implemente fkine(q) → T (matriz homogênea 4×4) a partir da descrição do Projeto 1 (DH, DH modificado ou produto de exponenciais — declare qual).
- **Validação contra o simulador**: em pelo menos **10 configurações** (inclua a de _home_, uma em cada limite de junta e algumas aleatórias), compare a pose calculada com a pose do efetuador lida no simulador.
- Reporte uma tabela com erro de posição (mm) e de orientação (graus, pelo ângulo de $R_{calc}^\top R_{sim}$).
✅ Critério: erro de posição < 1 mm e de orientação < 0,5°, ou justificativa da discrepância (offset de junta, sentido de rotação, referencial da base…).

**Parte B — Cinemática inversa**
- Implemente ikine(T_d) → q. Pode ser:
	- **analítica/geométrica** (desacoplamento de punho, quando o robô permitir), **ou**
	- **numérica** (Newton-Raphson ou DLS iterativo pela jacobiana).
- Se houver mais de uma solução (cotovelo acima/abaixo, punho invertido…), mostre-as no simulador e explique como o seu código escolhe uma.
- Trate pose **inalcançável** e **limite de junta**: o código não pode devolver lixo em silêncio.
- **Teste de ida e volta**: sorteie $N \geq 100$ configurações válidas $q_i$, calcule $T_i = fkine(q_i)$ e verifique $fkine(ikine(T_i)) \approx T_i$. Reporte taxa de sucesso, erro máximo e, se numérica, número médio de iterações.

**Parte C — Cinemática diferencial**
1. **Jacobiana**: implemente $J(q)$ (geométrica, $6 \times n$, ou reduzida ao espaço da tarefa do seu robô — declare o referencial e a dimensão). Valide contra **diferenças finitas** de fkine em várias configurações.
2. **Singularidades**: encontre as configurações singulares do seu robô — analiticamente quando possível ($\det J$, posto, $\sigma_{min} = 0$) — classifique-as em **de fronteira** ou **internas** e mostre pelo menos uma no simulador, com a interpretação física (que direção da ferramenta "some").
3. **Manipulabilidade**: calcule $w = \sqrt{\det(JJ^\top)}$, $\kappa = \sigma_{max}/\sigma_{min}$ e $\sigma_{min}$.

- Faça um **mapa de $w$** variando duas juntas relevantes (as demais fixas) e marque nele as singularidades encontradas no item 2.
- Desenhe o **elipsoide de manipulabilidade** (de velocidade linear) em pelo menos três configurações: bem condicionada, intermediária e próxima de singularidade.

**Parte D — Cenários com controle de velocidade**

As juntas devem ser comandadas **em velocidade** ($\dot{q}$), a partir de uma referência **no espaço da ferramenta** ($x_d(t)$, $\dot{x}_d(t)$), por _resolved-rate_ em malha fechada:

$$\dot{q} = J^{\dagger}(q)\big(\dot{x}_d + K(x_d - x)\big)$$
  com $J^{\dagger}$ = inversa, pseudo-inversa ou DLS. Requisitos para **todos** os cenários:
- Juntas no **modo de velocidade** do simulador (ex.: sim.setJointTargetVelocity no CoppeliaSim, controlador de velocidade no Gazebo/ROS 2). Se a plataforma não permitir, justifique e explique como a velocidade é imposta.
- **Limites reais** do robô (posição e velocidade de junta, da folha de dados) respeitados e marcados nos gráficos. Diga o que o seu controlador faz quando um limite seria violado (saturação, escalonamento da velocidade, parada…).
- Os gráficos usam o que foi **medido no simulador**, não só o que o modelo previu.

**Cenários mínimos**

| #   | Cenário                                                                                                                                                                                                        | O que precisa mostrar                                                                                                                              |
| --- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1   | **Movimento cartesiano a velocidade controlada** — reta (ou cordão de solda, passe de pintura…) com perfil de velocidade definido (constante ou trapezoidal), longe de singularidades                          | rastreamento de posição **e** de velocidade da ferramenta; orientação mantida (se aplicável)                                                       |
| 2   | **Passagem perto de uma singularidade** — trajetória que atravessa ou tangencia uma das singularidades da Parte C                                                                                              | comparação **pseudo-inversa pura × DLS** (com λ justificado, fixo ou em função de $\sigma_{min}$): pico de $\dot{q}$, erro de rastreamento, $w(t)$ |
| 3   | **Cenário do aluno** — ligado à aplicação do Projeto 1 (ex.: seguir alvo móvel, _jog_ por teclado/joystick, trajetória circular, tarefa com orientação, uso de redundância no espaço nulo para maximizar $w$…) | por que esse cenário exige controle de velocidade e o que ele revelou sobre o robô                                                                 |

**Gráficos obrigatórios (para cada cenário)**  
Uma figura com **eixo de tempo compartilhado**, painéis empilhados, para que se leia de cima para baixo o que as juntas fizeram, o que a ferramenta fez e o quão perto da singularidade o robô estava:
1. **Juntas**: $q_i(t)$ e $\dot{q}_i(t)$, com os limites de junta tracejados.
2. **Efetuador**: posição desejada × realizada (componentes $x, y, z$ ou 3D) e $\lVert v \rVert$ desejada × realizada; erro de rastreamento $\lVert e(t) \rVert$.
3. **Manipulabilidade**: $w(t)$ e $\sigma_{min}(t)$, com os instantes críticos marcados nos três painéis.
Complementos: trajetória do efetuador sobreposta ao mapa de $w$ da Parte C (quando fizer sentido) e, no cenário 2, as curvas pseudo-inversa e DLS no mesmo gráfico.
⚠️ Todo gráfico com título, eixos com unidade, legenda e mesma escala quando comparado.

---
**Uso de IA (LLM)**

O uso de assistentes de IA é **permitido e esperado** em todas as partes. O que se avalia não é se a IA foi usada, e sim **se o aluno sabe manipular o agente e ter senso crítico para entender, principalmente quando o que ela propõe não é exatamente o requisitado**.

**Diário de IA (*IA.md*, obrigatório)**

Registro curto, atualizado ao longo do projeto. Para cada episódio relevante:

| Campo               | Exemplo do que escrever                               |
| ------------------- | ----------------------------------------------------- |
| Ferramenta / modelo | nome e versão, se souber                              |
| Objetivo            | "gerar a tabela DH a partir da descrição do robô"     |
| Pedido (resumo)     | o prompt, ou o essencial dele                         |
| O que veio          | resumo da resposta / do código gerado                 |
| Estava correto?     | sim / parcialmente / não                              |
| Como verificaram    | teste, comparação com simulador, gráfico, conta à mão |
| Intervenção         | o que o aluno mudou, e por quê                        |

Inclua **pelo menos três episódios de intervenção** documentados — situações em que a saída da IA estava errada, incompleta ou inadequada e só foi resolvida com análise do aluno. Guarde a evidência (trecho do prompt/resposta, _diff_ do código, gráfico antes/depois).

💡 Lugares em que costuma valer a pena desconfiar: convenção DH trocada, referencial da jacobiana, ordem dos componentes do quatérnio, graus × radianos, sentido/offset de junta entre modelo e simulador e tratamento de singularidade.

---
**Vídeo (5 min)**

O vídeo é **a principal peça de avaliação** (8,0 de 10). Duração máxima de **5 minutos**: o que passar de 5:00 não é avaliado. Roteiro sugerido (os blocos correspondem aos critérios V1–V4 da avaliação):

| Critério | Conteúdo                                                                                                                       |
| -------- | ------------------------------------------------------------------------------------------------------------------------------ |
| —        | O robô e a aplicação do Projeto 1                                                                                              |
| V1       | FK validada; IK com múltiplas soluções; uma singularidade no simulador; mapa de $w$ e elipsoides                               |
| V2       | Os três cenários rodando **ao lado** dos gráficos de três painéis; pseudo-inversa × DLS no cenário 2                           |
| V3       | **IA**: como o grupo usou; **dois episódios de intervenção** com evidência na tela; **o que a IA sozinha não conseguiu fazer** |
| —        | O que o aprendeu / o que faria diferente                                                                                       |

O critério V4 (domínio e clareza) vale para o vídeo inteiro.
A parte de IA deve ser **concreta**: mostrar o prompt, a resposta, o erro e a correção. 
Afirmações genéricas ("a IA ajudou muito, mas às vezes errava") não pontuam.

---

**Entregáveis**

1. **Repositório** (link) com:
	1. README.md          como instalar e rodar cada parte e cada cenário
	2. IA.md              diário de IA
	3. cinematica/        fkine, ikine, jacobiana, manipulabilidade
	4. cenarios/          scripts dos cenários 1, 2 e 3
	5. simulacao/         cena(s) do simulador
	6. testes/            ida-e-volta da IK, jacobiana × diferenças finitas
	7. figuras/           gráficos gerados (PNG/PDF) + os dados (CSV)
2. **Vídeo** (link não listado no YouTube, Drive com acesso liberado ou arquivo).
3. **Relatório curto** (máx. ⟨4⟩ páginas, ou seção no README.md): tabelas das Partes A e B, singularidades encontradas, mapa de $w$, figuras dos cenários e discussão. 

**Avaliação (0 a 10)**
A nota vem principalmente do **vídeo** (8,0). O repositório (2,0) é a evidência de que o que aparece no vídeo é reproduzível. Sem penalidades: o que não for entregue ou mostrado só não pontua. Cada critério vai de 0 ao peso, proporcional ao atendimento.

| Critério                                     | Peso | Nota cheia quando…                                                                                          |
| -------------------------------------------- | ---- | ----------------------------------------------------------------------------------------------------------- |
| **Entrega** — código e relatório             | 2,0  | o código roda seguindo o README.md e gera as figuras; relatório e IA.md entregues                           |
| **V1** — Cinemática e análise diferencial    | 2,0  | FK validada, IK funcionando, uma singularidade mostrada no simulador e a manipulabilidade interpretada      |
| **V2** — Cenários com controle de velocidade | 2,0  | os três cenários rodando ao lado dos gráficos, com leitura dos gráficos e a comparação pseudo-inversa × DLS |
| **V3** — Uso de IA                           | 2,0  | dois episódios de intervenção mostrados na tela e o que a IA não fez sozinha, de forma concreta             |
| **V4** — Domínio e clareza                   | 2,0  | Falar e explicar com as próprias palavras e vídeo cabe em 5 min                                             |

Referência rápida para cada critério de 2,0: **2** atende · **1** atende em parte · **0** não aparece.

**Checklist antes de entregar**
- [ ] fkine bate com o simulador (tabela na Parte A)
- [ ] teste de ida-e-volta da IK passa e está no repositório
- [ ] jacobiana confere com diferenças finitas
- [ ] singularidades listadas, classificadas e uma mostrada no simulador
- [ ] mapa de $w$ e três elipsoides
- [ ] cenários 1, 2 e 3 rodam com juntas em modo velocidade
- [ ] uma figura de três painéis por cenário, com dados do simulador
- [ ] IA.md com ≥ 3 episódios de intervenção e evidência
- [ ] vídeo ≤ 5 min, com todos os integrantes

**Referências**
- Material da disciplina: [06-cinematica-diferencial](https://github.com/glauberrleite/curso-robotica/tree/main/06-cinematica-diferencial) e os exemplos rrr/rrr_jacobian.py e roarm-m2/.
- Lynch, K. M.; Park, F. C. _Modern Robotics_. Cambridge, 2017. Caps. 4–6.
- Siciliano, B. et al. _Robotics: Modelling, Planning and Control_. Springer, 2009. Caps. 2–3.
- Corke, P. _Robotics, Vision and Control_ (Python). 3. ed. Springer, 2023. Caps. 7–8.