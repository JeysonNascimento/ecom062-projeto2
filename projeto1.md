# Atividade de Código (opcional) — Simulação Física de Robôs

**Valor:** até 2 pontos extras na AV1 (nota $C$)
**Formato:** individual

## Objetivo

Nesta atividade você vai colocar um robô para funcionar em um **simulador físico**. Isso inclui escolher a ferramenta, ler a documentação e resolver os problemas que aparecerem. É uma atividade de pesquisa: o conteúdo vai além da aula.

## O que fazer

1. **Escolha um simulador** (todos são gratuitos e rodam em Linux, Windows e macOS):

   | Simulador | Por que considerar | Por onde começar |
   |---|---|---|
   | **MuJoCo** | Leve, rápido, API Python simples (`pip install mujoco`). Tem dezenas de robôs prontos no *MuJoCo Menagerie* (UR5e, Franka Panda, KUKA iiwa...). | mujoco.readthedocs.io, github.com/google-deepmind/mujoco_menagerie |
   | **CoppeliaSim (Edu)** | Interface gráfica completa, com biblioteca de robôs industriais e objetos de cena (esteiras, paletes, prateleiras). Controle por Python via *ZMQ Remote API*. Já usamos na disciplina (`rrr/simulation.ttt`). | coppeliarobotics.com |
   | **Genesis** | Simulador mais recente, voltado a IA e robótica, em Python (`pip install genesis-world`). Carrega modelos URDF/MJCF. | genesis-embodied-ai.github.io |

   Pode usar outro simulador (Gazebo, Isaac Sim, PyBullet, Webots...), desde que avise o professor antes.

2. **Escolha um robô.** De preferência um manipulador industrial real (UR, KUKA, ABB, Fanuc, Franka, SCARA...). Pode usar um modelo pronto; não precisa modelar do zero.além
- Avise no classroom para que não haja repetição de robô.

3. **Monte um cenário** coerente com o uso desse robô: célula de fábrica, armazém, bancada de laboratório, estação espacial etc. Precisa ter alguns objetos além do chão (mesa, caixas, esteira, peças).

4. **Movimente as juntas por código** (não vale só arrastar os sliders da interface). No mínimo:
   - mover cada junta individualmente, mostrando sua faixa de movimento (limites);
   - fazer pelo menos um movimento coordenado, com várias juntas ao mesmo tempo, que tenha sentido no cenário (ex.: levar a garra da posição de repouso até perto de uma caixa).

   Não é necessário cinemática inversa, controle de força ou pegar objetos. Se fizer, ótimo, mas não vale nota a mais.

## Uso de IA (LLMs e MCP): permitido e incentivado, com responsabilidade

Pode (e deve) usar assistentes de IA como ChatGPT, Claude, Gemini, Copilot etc. para instalar o simulador, entender a API, depurar erros e gerar código. Vale também pesquisar **servidores MCP** (*Model Context Protocol*): alguns simuladores já têm servidores MCP feitos pela comunidade, que permitem que um assistente de IA manipule a cena e o robô diretamente. Explorar isso é um ótimo diferencial na apresentação.

As regras são:
- **Você responde pelo código.** Na apresentação, pode ser perguntado o que qualquer trecho faz. "Foi a IA que fez" não é resposta.
- **Declare o uso.** No README, escreva uma seção curta "Uso de IA" contando:
  - quais ferramentas usou e para quê;
  - um exemplo em que a IA ajudou de verdade;
  - um exemplo em que ela errou ou atrapalhou, e como você percebeu.
- A ideia é praticar o uso da IA como ferramenta de engenharia: delegar, verificar e entender. Não é para terceirizar o aprendizado.

## Entrega (Classroom)

1. **Código:** link de um repositório (GitHub/GitLab) ou um `.zip`, contendo:
   - o(s) script(s) e arquivo(s) de cena;
   - um `README.md` com: simulador e versão, como instalar e rodar, e a seção "Uso de IA".
2. **Vídeo de no máximo 5 minutos** (link do YouTube não listado, do Drive etc.) mostrando a simulação rodando: o cenário, cada junta se movendo e o movimento coordenado. Pode ser só gravação de tela, sem narração.

## Apresentação em sala

O vídeo será exibido em sala e você vai comentá-lo ao vivo. Seu comentário deve responder:

- **Motivação e aplicação:** por que esse robô? Onde esse tipo de robô costuma ser usado na indústria?
- **Configuração e espaço de trabalho:** quantos graus de liberdade? Que tipos de junta (R/P)? Quais os limites das juntas? Qual o formato aproximado do espaço de trabalho? (Use os conceitos da aula 02.)
- **Experiência com o simulador:** o que foi fácil, o que deu trabalho, se recomendaria aos colegas e como foi o uso de IA/MCP.

## Avaliação (2,0 pontos)

| Critério | Pontos |
|---|---|
| Simulação funcionando: robô em um cenário coerente, juntas movidas por código conforme o item 4 | 0,8 |
| Apresentação: motivação/aplicação, configuração e espaço de trabalho explicados corretamente, domínio do código | 0,8 |
| Código e README: organizado, reproduzível (dá para rodar seguindo o README) | 0,4 |


## Dicas

- **Comece pela instalação, hoje.** O passo mais demorado costuma ser fazer o simulador rodar na sua máquina.
- No MuJoCo, `python -m mujoco.viewer` abre um visualizador interativo. Comece carregando um robô do Menagerie antes de montar a cena.
- No CoppeliaSim, explore o *Model browser* (robôs, móveis, esteiras) e controle a cena com o cliente Python da *ZMQ Remote API*.
- Antes de pedir código para a IA, peça para ela **explicar** a estrutura do arquivo de cena (MJCF, URDF ou a hierarquia do CoppeliaSim). Fica muito mais fácil corrigir os erros depois.
