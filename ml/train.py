# train.py - huan luyen Logistic Regression tu data.csv va xuat color_model.h cho ESP32
# Chay: python train.py            -> tao color_model.h trong thu muc hien tai
#       python train.py ../src/color_model.h
import sys
import numpy as np
import pandas as pd
from sklearn.linear_model import LogisticRegression
from sklearn.preprocessing import StandardScaler
from sklearn.pipeline import make_pipeline
from sklearn.model_selection import train_test_split, cross_val_score
from sklearn.metrics import classification_report, confusion_matrix

OUT = sys.argv[1] if len(sys.argv) > 1 else "color_model.h"

df = pd.read_csv("data.csv", header=None, names=["label", "r", "g", "b", "c"])
df = df[(df[["r", "g", "b", "c"]] < 30000).all(axis=1)]   # bo mau bi het thoi gian cho

counts = df.label.value_counts()
print("So mau moi lop:\n", counts, "\n")
if counts.min() < 30:
    print("CANH BAO: co lop duoi 30 mau, nen thu them.")
if "nen" not in counts:
    print("CANH BAO: khong co lop 'nen' -> firmware khong phat hien duoc vat duoi cam bien mau bang ML.")
if len(counts) < 2:
    sys.exit("Can it nhat 2 lop.")


def features(r, g, b, c):
    # PHAI giong het ham predictColor() trong firmware
    r, g, b, c = [np.maximum(np.asarray(v, dtype=float), 1.0) for v in (r, g, b, c)]
    return np.column_stack([c / r, c / g, c / b, np.log(c)])


X = features(df.r, df.g, df.b, df.c)
y = df.label.values

# Danh gia
Xtr, Xte, ytr, yte = train_test_split(X, y, test_size=0.25, stratify=y, random_state=0)
model = make_pipeline(StandardScaler(), LogisticRegression(C=10, max_iter=5000))
model.fit(Xtr, ytr)
pred = model.predict(Xte)
print(classification_report(yte, pred))
print("Ma tran nham lan (hang = that, cot = doan):")
print(model.classes_)
print(confusion_matrix(yte, pred, labels=model.classes_))
cv = cross_val_score(make_pipeline(StandardScaler(), LogisticRegression(C=10, max_iter=5000)), X, y, cv=5)
print(f"\nCross-validation 5 lan: {cv.mean():.3f} +/- {cv.std():.3f}\n")

# Huan luyen lai tren toan bo du lieu de xuat
sc = StandardScaler().fit(X)
clf = LogisticRegression(C=10, max_iter=5000).fit(sc.transform(X), y)
classes = list(clf.classes_)
coef, bias = clf.coef_, clf.intercept_
if len(classes) == 2:                       # sklearn chi tra 1 hang cho 2 lop
    coef = np.vstack([-coef[0], coef[0]])
    bias = np.array([-bias[0], bias[0]])


def arr(a):
    return ", ".join(f"{v:.8g}f" for v in np.ravel(a))


with open(OUT, "w") as f:
    f.write("#pragma once\n")
    f.write(f"const int NCLS = {len(classes)};\n")
    f.write("const char* CLS_NAME[NCLS] = {" + ", ".join(f'"{c}"' for c in classes) + "};\n")
    f.write(f"const float MEAN[4]  = {{{arr(sc.mean_)}}};\n")
    f.write(f"const float SCALE[4] = {{{arr(sc.scale_)}}};\n")
    f.write("const float W[NCLS][4] = {\n")
    for row in coef:
        f.write(f"  {{{arr(row)}}},\n")
    f.write("};\n")
    f.write(f"const float BIAS[NCLS] = {{{arr(bias)}}};\n")
print(f"Da ghi {OUT} ({len(classes)} lop: {classes})")
print("Buoc tiep: chep file vao src/ canh main.cpp, build va upload lai.")
