# Uploading this repository to GitHub

The repository is about 120 MB. The largest file is `data/bags/flightA_rosbag2_2026_08_26-18_49_01_0.mcap` (≈40 MB).

- **GitHub web upload (drag and drop)** accepts files up to **25 MB** each. The flight-A bag will be
  rejected that way.
- **Git on the command line** accepts files up to 100 MB, and warns above 50 MB. Every file here is under 50 MB.

Recommended (command line), from inside the extracted folder:

```bash
git init                      # skip if you cloned your existing repository instead
git remote add origin https://github.com/<your-user>/<your-repo>.git   # skip if cloned
git add .
git commit -m "Organise FYDP repository: code, simulation, flight data, analysis, docs"
git branch -M main
git push -u origin main       # use --force only if you really mean to replace the remote history
```

If your existing repository already has commits, clone it, copy these files in, then `add`, `commit` and `push`.

### Optional: Git LFS for the flight logs
To keep the Git history small, track the binary logs with LFS **before** the first commit:

```bash
git lfs install
git lfs track "*.mcap" "*.ulg"
git add .gitattributes
```

### Alternative: keep raw logs only on Zenodo
After the Zenodo deposit is published, you can delete `data/bags/` and `data/ulogs/` from the repository
and link the Zenodo DOI from `data/README.md`. Then `analysis/reproduce.sh` needs those files downloaded
back into the same folders.

### Before making it public
- Code is under the MIT licence in `LICENSE`. Data and figures still need their own licence
  (CC BY 4.0 is proposed; see the README's *Licence* section).
- The raw logs contain the GNSS location of the test field.
