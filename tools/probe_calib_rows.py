exec(open('tools/audit_calib_failure.py',encoding='utf-8-sig').read().split('c.imwrite')[0])
for q in [.45,.35,.25,.2,.15]:
 print(q,clusters(np.flatnonzero(row>row.max()*q),30))
