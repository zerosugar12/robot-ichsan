# robot-ichsan

Monorepo untuk pengembangan sistem kontrol dan perangkat lunak robotika (`robot-ichsan`).

## Struktur Monorepo

```text
robot-ichsan/
├── .github/workflows/   # Konfigurasi CI/CD (GitHub Actions)
├── docs/                # Dokumentasi desain dan catatan rilis
├── firmware/            # Kode mikrokontroler / embedded
├── simulation/          # Skrip simulasi sistem kontrol
├── software/            # Modul perangkat lunak kontrol (Python)
│   └── pid_controller/  # Implementasi kontroler PID
└── tests/               # Unit test
```

## Menjalankan Unit Test

```bash
pytest -v
```
