# Vídeos

| Arquivo | Conteúdo | Duração |
|---|---|---|
| `warehouse_30.mp4` | Execução completa da prova: T1–T7, com o evento dinâmico em 45 s e a pontuação de 30 pontos | 102 s |
| `warehouse_21.mp4` | Demonstração do vídeo de referência do upstream: T1–T5, sem o evento dinâmico (`mode:=demo`), teto de 21 pontos | 62 s |

Comandos usados:

```bash
# 30 pontos (padrão)
./scripts/run.sh headless:=false show_rviz:=true auto_start:=true

# 21 pontos (demonstração)
./scripts/run.sh headless:=false show_rviz:=true auto_start:=true mode:=demo
```

Os vídeos estão em 1920×1080, 30 fps, H.264/AAC. Os arquivos `.webm`
originais, de alta taxa de bits, não são versionados (veja `.gitignore`).
