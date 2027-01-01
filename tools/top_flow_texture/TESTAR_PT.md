# Testar textura de topo por caudal (experimental)

1. Extrair o ZIP para uma pasta independente e abrir Testar_Textura_Fluxo.cmd.
2. Em **Print Settings > Layers and Perimeters > Fuzzy skin (experimental)**,
   ativar **Top flow texture**. Está desligado por predefinição.
3. Começar com **Top flow variation = 8%** e
   **Top flow texture wavelength = 2 mm**. A intensidade regula a variação de
   extrusão E, não a altura Z. Intervalos 0–15% e 1–8 mm, respetivamente.
4. Em modo Expert, **Print Settings > Speed > Pressure equalizer (experimental)**,
   deixar **Max volumetric slope positive = 0** e
   **Max volumetric slope negative = 0** (mm³/s²), para que o equalizador não
   altere as variações de caudal. São ajustes do slicer, não de firmware.
   Manter os limites volumétricos normais da impressora e filamento.
5. Usar enchimento de topo retilíneo/monotónico e desativar Ironing (alisamento).
   Imprimir primeiro uma pequena amostra plana com o material habitual.
   Comparar com a mesma amostra sem textura antes de usar uma peça grande.

Os movimentos XY são subdivisões dos segmentos originais; Z fica constante na
camada. O volume de material é conservado e o pico de caudal é limitado. A
rugosidade impressa e o efeito do material ainda precisam de teste físico.
É independente do Fuzzy Skin das paredes. Não ativa impressão não planar;
a combinação com a trajetória não planar requer nova certificação de segurança.

Esta versão portátil conserva as correções Scarf, os suportes forçados pela
base e a importação da envolvente da cabeça STEP/STL. Não instala por cima da
versão habitual.
