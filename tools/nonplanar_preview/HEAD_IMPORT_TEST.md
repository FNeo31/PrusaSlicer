# PrusaSlicer — teste da importação da cabeça (edição sem impressão não planar)

Esta edição permite importar STEP (incluindo assemblies completos) ou STL, verificar a ponta no referencial original, visualizar a envolvente e guardar o perfil. **Não contém os modos de impressão Z Contouring, Fuzzy Z ou camadas curvas.** As trajetórias e G-code de impressão permanecem planares (inclui suporte forçado desde a base e Scarf anteriormente testado). O ensaio de Fuzzy Z de integração não passou; essa função fica na branch de desenvolvimento, não nesta edição.

A origem do modelo deve ser a ponta do bico em (0,0,0), XYZ na orientação real, unidades mm. Inclui ventoinhas, coberturas e todos os componentes físicos. A importação STEP utiliza o OCCT existente, tolerância linear 0,005 mm, angular 5° e envolvente conservadora com mais 0,02 mm; a folga escolhida no menu é adicional. Não há translação/escala automática.

1. Abre `Testar_Cabeca.cmd` (directório `data-cabeca` isolado). Configuração → Não planar: cabeça e bico → Importar STEP / STL.
2. Importa o assembly completo; não precisa fundir sólidos. Confirma dimensões e XYZ. A cruz laranja é a ponta. Verificar envolvente mostra bandas verdes nas elevações XZ/YZ.
3. Se a cabeça tiver geometria abaixo de Z0, a orientação ou origem estão erradas e não é possível validar. STEP com faces abertas/incompletas é recusado. Confirma montagem e ponta reais antes de gravar perfil.
4. Os exemplos incluídos em `fixtures/nonplanar_head_origin.step`/`.stl` é apenas desenho matemático, não corresponde a nenhuma impressora: X[-1;7], Y[-5;1], Z[0;6] mm; envelope STEP X[-1.02;7.02], Y[-5.02;1.02], Z[0;6.02]. Nunca utilizar para impressão física.

## Diagnóstico CLI

`prusa-slicer-console.exe --check-nonplanar-head HEAD.step` (ou `.stl`) chama o mesmo importador da janela e apresenta JSON com tip, dimensões, envolvente e tolerância. Sem G-code, sem guardar perfil. `--nozzle-diameter 0.6` é opcional; predefinição 0,4 e folga demonstrativa 0,15 mm. `physical_confirmed` é sempre false: este diagnóstico apenas verifica geometria.

## Teste CI

`python tools/nonplanar_preview/test_head_import_cli.py PATH_TO_PRUSA_SLICER_CONSOLE` testa os dois formatos, geometria e casos inválidos. `python tools/nonplanar_preview/test_import_only_cli.py PATH_TO_PRUSA_SLICER_CONSOLE` verifica que os modos não planares não existem nesta edição. O ensaio Fuzzy Z mantém-se no candidato experimental para corrigir o problema identificado.
