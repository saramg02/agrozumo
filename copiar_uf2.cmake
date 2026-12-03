# copia los .uf2 de una carpeta (DE) a otra (A); lo usa CMakeLists.txt
file(GLOB archivos ${DE}/*.uf2)
file(COPY ${archivos} DESTINATION ${A})
