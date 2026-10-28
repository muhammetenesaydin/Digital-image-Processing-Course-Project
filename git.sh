#!/usr/bin/env bash

set -e

# 1. Git deposu kontrolü ve ilklendirme
if [ ! -d ".git" ]; then
    echo ">> Bu klasörde bir Git deposu bulunamadı. Başlatılıyor..."
    git init
    git branch -M main
    
    echo ""
    read -rp "GitHub Repo SSH/HTTPS linkini girin (örn: git@github.com:...): " REMOTE_URL
    if [ -n "$REMOTE_URL" ]; then
        git remote add origin "$REMOTE_URL"
        echo ">> Remote origin eklendi: $REMOTE_URL"
    fi
else
    echo ">> Mevcut Git deposu tespit edildi."
    if ! git remote | grep -q "^origin$"; then
        echo ""
        read -rp "origin adresi eksik. GitHub Repo SSH/HTTPS linkini girin: " REMOTE_URL
        if [ -n "$REMOTE_URL" ]; then
            git remote add origin "$REMOTE_URL"
        fi
    fi
fi

# 2. Değişiklikleri stage alanına alma
echo ">> Değişiklikler taranıyor (git add .)..."
git add .

# 3. Commit edilecek değişiklik var mı kontrolü
if git diff --cached --quiet; then
    echo ">> Commit edilecek yeni bir değişiklik bulunmuyor. İşlem sonlandırıldı."
    exit 0
fi

# 4. Commit mesajını kullanıcıdan alma
echo ""
read -rp "Commit mesajını girin: " COMMIT_MSG
if [ -z "$COMMIT_MSG" ]; then
    COMMIT_MSG="Update: $(date '+%Y-%m-%d %H:%M:%S')"
    echo ">> Boş bırakıldı, varsayılan mesaj atandı: '$COMMIT_MSG'"
fi

git commit -m "$COMMIT_MSG"

# 5. Branch Seçimi / Yönetimi
CURRENT_BRANCH=$(git branch --show-current)
[ -z "$CURRENT_BRANCH" ] && CURRENT_BRANCH="main"

echo ""
echo "----------------------------------------"
echo "Mevcut Yerel Dalları (Branches):"
git branch --format="  * %(refname:short)"
echo "Şu an aktif dal: [$CURRENT_BRANCH]"
echo "----------------------------------------"
read -rp "Hangi dala pushlamak istiyorsun? (Boş bırakırsan: '$CURRENT_BRANCH'): " TARGET_BRANCH

# Kullanıcı boş bırakırsa mevcut dalı korur
if [ -z "$TARGET_BRANCH" ]; then
    TARGET_BRANCH="$CURRENT_BRANCH"
fi

# Seçilen dal mevcut değilse yeni oluştur ve geç
if ! git show-ref --verify --quiet "refs/heads/$TARGET_BRANCH"; then
    echo ">> '$TARGET_BRANCH' adında yeni bir dal oluşturuluyor ve geçiş yapılıyor..."
    git checkout -b "$TARGET_BRANCH"
else
    if [ "$TARGET_BRANCH" != "$CURRENT_BRANCH" ]; then
        echo ">> '$TARGET_BRANCH' dalına geçiliyor..."
        git checkout "$TARGET_BRANCH"
    fi
fi

# 6. Remote kontrolü ve Push
if git remote | grep -q "^origin$"; then
    echo ">> origin/$TARGET_BRANCH dalına pushlanıyor..."
    git push -u origin "$TARGET_BRANCH"
    echo ">> Başarıyla gönderildi!"
else
    echo "!! origin adresi tanımlı olmadığı için pushlanamadı. Sadece yerel commit alındı."
fi