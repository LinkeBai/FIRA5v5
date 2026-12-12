from pathlib import Path
p=Path('CMakeLists.txt');s=p.read_text(encoding='utf8');needle='    set(STD13_1442_DIR '
a=s.index(needle);s=s[:a]+'''    set(STD13_1425_DIR "${CMAKE_BINARY_DIR}/std13_baseline1425")
    file(MAKE_DIRECTORY "${STD13_1425_DIR}")
    configure_file(std13_runs/corner_shot_20261004/before_DecisionMakingx.cpp "${STD13_1425_DIR}/DecisionMakingx.cpp" COPYONLY)
    configure_file(std13_runs/corner_shot_20261004/before_DecisionMakingx.h "${STD13_1425_DIR}/DecisionMakingx.h" COPYONLY)
    add_executable(std13_baseline1425_reference tests/std13_golden/reference_main.cpp "${STD13_1425_DIR}/DecisionMakingx.cpp" "${STD13_REFERENCE_DIR}/Geometry.cpp")
    target_include_directories(std13_baseline1425_reference PRIVATE "${STD13_1425_DIR}" src/std13/legacy)
    target_compile_options(std13_baseline1425_reference PRIVATE /W0 /permissive)
    target_compile_definitions(std13_baseline1425_reference PRIVATE _CRT_SECURE_NO_WARNINGS)
'''+s[a:];p.write_text(s,encoding='utf8')
p=Path('tests/std13_golden/port_test.cpp');s=p.read_text(encoding='utf8');s=s.replace('bool strictBaseline=argc>2 && std::string(argv[2])=="baseline1442";','bool baseline1425=argc>2 && std::string(argv[2])=="baseline1425";\n bool strictBaseline=baseline1425 || (argc>2 && std::string(argv[2])=="baseline1442");')
s=s.replace('r.prepare(p);cases++;','p.original1425Shot=baseline1425;p.isolatedPositionHistory=!baseline1425;\n   r.prepare(p);cases++;');p.write_text(s,encoding='utf8')
