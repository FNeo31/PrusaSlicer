# Acabamento não planar · primeira pré-visualização

Esta versão é um protótipo separado do PrusaSlicer Hybrid. Não modifica a
instalação atual, não produz G-code e não comunica com a impressora.

Em Windows, extrai o ZIP e abre `Abrir_Previsualizacao.cmd`. Precisas de
Python 3 com Tkinter. A demonstração de um topo curvo abre logo: o verde
significa candidato sem colisão **no cenário fornecido**, vermelho é
colisão e cinzento é zona para manter planar. Resultado sintético:
157 segmentos candidatos com folga, 99 em colisão, 148 acima da inclinação.

## Experimentar os teus modelos

1. **Topo da peça (STL)**: superfície final que queres alisar.
2. **Base já impressa (STL)**: é o sólido planeado abaixo da pele final,
   alojado no mesmo referencial da peça. Sem ele, o protótipo não assume suporte.
3. **Cabeça: componentes STL**: bico, bloco e conduta/ventoinha ou invólucro.
   Usa STL separado por componente quando possível: cada um tem a sua caixa
   envolvente. Os modelos devem estar alinhados aos eixos da impressora.
   Indica **X, Y, Z da ponta do bico** no CAD da cabeça (em mm).
4. **Outros obstáculos (STL)**: acrescenta por exemplo zonas de peça
   já depositada, cabeças vizinhas ou fixações que possam interferir.
5. Só assinala a confirmação de inventário se for completo. Sem ela,
   os candidatos são marcados como «Folga não confirmada».

Podes guardar e voltar a carregar o perfil da cabeça. O perfil é um JSON
local com caminhos para os STL e posições; não inclui os modelos.

## Decisões que tomei para a primeira fase

| Decisão | Opção inicial |
|---|---|
| Âmbito | Só a pele superior de topos curvos numa impressora XYZ, sem inclinar o bico. Perímetros, infill, suportes e Scarf ficam como estavam. |
| Ativação | Experimental e desligada por predefinição na futura integração; esta pré-visualização não altera o slicer. |
| Se houver colisão ou falta de suporte | Manter planar só a zona excluída; não cancelar a peça inteira nem forçar uma passagem. |
| Referencial da cabeça | STL em milímetros, eixos da máquina e ponta do bico indicada pelo utilizador. Não adivinhar a origem ou a rotação do STL. STL primeiro; 3MF com unidades nativas é o próximo formato. |
| Folga, inclinação e amostragem | 0,50 mm de folga adicional, 20° de inclinação e 0,60 mm de passo de **diagnóstico**. Todos editáveis; não são limites medidos da tua impressora. |
| Apoio da pele | Espessura nominal entre 0,12 e 0,30 mm no diagnóstico. Sem base fornecida ou com descontinuidade, fica planar. |
| Sequência | Começar com uma peça, uma cabeça e sem torre de purga. A futura exportação tem de validar também aproximações, deslocações e ordem de impressão. |
| Ficheiros | Não incluir quaisquer STL teus no Git por defeito. A aplicação atual de impressão não é substituída. |

## O que falta para um instalador que imprima

Este teste usa caixas envolventes conservadoras por componente da cabeça e
por obstáculo. Podem ser recusadas zonas que uma verificação de volumes mais
precisa aceitaria. O verde não inclui a folga dinâmica da impressora, as
ligações entre segmentos, os limites de máquina, a calibração nem a validação
física da cabeça. Não uses estes percursos para imprimir.

Na integração nativa do PrusaSlicer, a pele curva deve **substituir** porções
da última pele plana, não ser uma extrusão extra em cima. Falta reservar a
espessura e verificar limites de fluxo, suporte, transição planar–curva,
montagem do bico, ocupação anterior por ordem e a folga durante todas as
deslocações; depois, validar G-code sem Scarf, com Scarf e num corpo de ensaio.

Para afinar a tua máquina, o input que falta é o STL/conjunto da cabeça,
com a ponta do bico identificada, acompanhado de um STL pequeno com o topo
que pretendes alisar. A versão atual é independente do Scarf.

Referência primária: [Investigação da Universidade de Hamburgo e implementação no Slic3r](https://tams.informatik.uni-hamburg.de/research/3d-printing/nonplanar_printing/index.php).
