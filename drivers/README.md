# Trained drivers

`./train.sh` writes here, one folder per rival persona:

```
drivers/<persona>/
  log.md                 one row per training round (time, model, outcome, score, reason)
  history/round-NNN/     prompt.txt, response.txt, <Class>.java, report.txt (gym feedback)
  best/                  the best version that passed the validation gate:
                         <Class>.java, classes/, report.txt, meta.properties
```

The game and `./gym.sh list` load every `best/` folder whose `meta.properties` says
`validated=true` and whose source still matches the stored SHA-256. Edit a best source by
hand and it disappears from the rival list until it is trained (validated) again.

No API key is ever written to this folder.
