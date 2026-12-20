# PrusaSlicer Hybrid — configuração não planar (Windows x64)

1. Extrai o ZIP para uma pasta sua.
2. Abre `Testar_Nao_Planar.cmd`. Os dados ficam em `data-nao-planar`; a instalação e os perfis atuais não são alterados.
3. Seleciona o perfil FFF da tua impressora e abre **Configuração → Não planar: cabeça e bico**.
4. Define o tipo, o diâmetro e a saliência do bico. São propriedades do perfil de ensaio, não alteram o perfil normal de impressão.
5. Se tiveres um modelo, importa `.step`, `.stp` ou `.stl`. A cabeça nunca é acrescentada à mesa de impressão. O STL é interpretado em milímetros.
6. Indica o XYZ da ponta do bico no referencial do modelo. Confirma a cruz laranja em XY e XZ e guarda. Mantém o ficheiro original no mesmo local para o abrir de novo.

**Limite deste ensaio:** configuração e inspeção da cabeça. O fatiamento continua planar. Não permite ainda gerar acabamento não planar nem certificar folgas. A folga e a saliência predefinidas são pontos de partida, não medidas da tua máquina.
