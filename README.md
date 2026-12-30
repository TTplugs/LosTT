# LosTT · LV2 para S2400

Coloración de cinta con interpolación entre doce perfiles y control de la separación estéreo de las fluctuaciones.

[Panel y prueba de escucha](docs/LosTT.md) · [Mediciones R1](docs/LosTT-resultados.txt)

## Compilación e instalación

En Linux ARM64 con GNU Make, GCC, G++, pkg-config y las cabeceras de desarrollo LV2, ejecuta desde una copia limpia del repositorio

```sh
make -j1 all
```

Las carpetas `.lv2` se encuentran en la raíz del proyecto. Copia al directorio de plugins de la tarjeta la carpeta de cada plugin que quieras probar con su biblioteca `.so`, `manifest.ttl` y el otro archivo `.ttl`. Guarda la versión anterior fuera de la ruta de búsqueda para evitar duplicar la URI. Vuelve a escanear los plugins y empieza con el volumen bajo.

## Comprobaciones

Los binarios ARM64 de R1 se probaron en QEMU a 44,1 y 48 kHz. Las guías recogen los ajustes de escucha y las mediciones. Queda por comprobar el panel, el sonido y el consumo de CPU en la S2400 física.

## 12 Models (requested set)

- `0` VHS
- `1` Porter Studio
- `2` Camcorder
- `3` Dictaphones
- `4` Kids' Toy Tape Machine
- `5` Sony Walkman
- `6` Broken
- `7` Reel-To-Reel
- `8` VCR 2
- `9` Cassette 2
- `10` Cassette 3
- `11` Digital

[README de la versión anterior](https://github.com/TTplugs/LosTT/blob/63067e37005fe8125482e927d78ffb4d30e0703d/README.md)
